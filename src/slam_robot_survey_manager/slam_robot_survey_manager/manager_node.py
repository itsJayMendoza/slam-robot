"""Stop-and-scan survey manager.

    ros2 launch slam_robot_bringup survey.launch.py        (Nav2 + WiFi scanner + this node)

For each waypoint: NAVIGATE (Nav2 NavigateToPose) -> SETTLE (odometry still for settle_s) ->
SCAN (ScanAtWaypoint, dwell_s) -> LOG (every beacon, at the localized pose) -> next. A waypoint Nav2
cannot reach is tried once more, then marked inaccessible. The session folder has the same files
as the hand-carried walk survey (records.json, waypoints.json, notification.json), so the laptop's
`postprocess` reads it unchanged; survey_meta.json, plan/ and map/ are extras.

Control over plain std_msgs/String (so the Jazzy laptop window works with the Humble robot):
  /survey/command  plan | start | pause | resume | stop | spacing <m> | dwell <s>
                   | skip <id> | unskip <id> | label <text> (default: automatic survey_001, ...)
  /survey/status   one line, latched;  /survey/markers  the stops on the map (MarkerArray)
"""
import json
import math
import os
import re
import shutil
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from slam_robot_interfaces.action import ScanAtWaypoint
from slam_robot_waypoints.generator import generate_waypoints
from slam_robot_waypoints.grid import load_map_yaml
from slam_robot_waypoints.io import load_waypoints, save_waypoints
from slam_robot_wifi_scanner.session import SessionWriter

from .plan import INACCESSIBLE, PENDING, SCANNED, SKIPPED, SurveyPlan, yaw_deg
from .records import best_ap, raw_to_beacon
from .settle import SettleDetector

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
IDLE, NAVIGATE, SETTLE, SCAN, PAUSED, DONE = "IDLE", "NAVIGATING", "SETTLING", "SCANNING", "PAUSED", "DONE"
DWELLS = (5.0, 10.0, 15.0)


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SurveyManager(Node):
    def __init__(self):
        super().__init__("survey_manager")
        p = self.declare_parameter
        self.map_yaml = os.path.expanduser(p("map_yaml", "~/maps/room1_run2.yaml").value)
        self.waypoints_file = os.path.expanduser(p("waypoints_file", "").value)
        self.spacing = float(p("spacing", 1.0).value)
        self.clearance = float(p("clearance", 0.25).value)
        self.dwell = float(p("dwell_s", 10.0).value)
        self.sessions_dir = Path(os.path.expanduser(p("sessions_dir", "~/sessions").value))
        self.floor = str(p("floor", "1").value)
        self.label = str(p("label", "").value)
        self.targets = [s for s in p("target_ssids", [""]).value if s]
        self.max_nav = int(p("max_nav_attempts", 2).value)
        # if Nav2 gives up this close to a point, scan where the robot stands (its real pose is
        # logged, and a WiFi reading 10-25 cm off the plan is as good as on it)
        self.close_enough = float(p("close_enough_m", 0.25).value)
        self.settle = SettleDetector(float(p("settle_lin_tol", 0.01).value),
                                     float(p("settle_ang_tol", 0.02).value),
                                     float(p("settle_s", 1.0).value))
        self.settle_timeout = float(p("settle_timeout_s", 8.0).value)

        self.state, self.plan, self.writer, self.session_dir = IDLE, None, None, None
        self.stop_now, self.goal = None, None
        self.pause_requested = False
        self.settle_t0 = 0.0
        self.scan_elapsed = 0.0
        self.scan_pose = None
        self.wps = []
        self.last_text = "ready"
        self.meta = {}

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.scanner = ActionClient(self, ScanAtWaypoint, "scan_at_waypoint")
        self.status_pub = self.create_publisher(String, "survey/status", LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, "survey/markers", LATCHED)
        self.create_subscription(String, "survey/command", self.on_command, 10)
        self.create_subscription(Odometry, "odometry/filtered", self.on_odom, 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, lambda: self.publish(None))   # refresh ETA / scan time
        self.publish("ready: press Plan to place the survey points")

    # ---- commands -----------------------------------------------------------------------
    def on_command(self, msg):
        words = msg.data.strip().split(maxsplit=1)
        if not words:
            return
        cmd, arg = words[0].lower(), (words[1] if len(words) > 1 else "")
        busy = self.state in (NAVIGATE, SETTLE, SCAN, PAUSED)
        try:
            if cmd == "spacing" and not busy:
                self.spacing = float(arg)
                self.make_plan()
            elif cmd == "dwell":
                d = float(arg)
                if d <= 0:
                    raise ValueError("dwell must be > 0")
                self.dwell = d
                self.publish(f"dwell {d:g} s" + (" (from the next stop)" if busy else ""))
            elif cmd == "label" and not busy:
                self.label = arg.strip()
                self.publish(f"label set: {self.label or '(automatic)'}")
            elif cmd in ("skip", "unskip"):
                self.skip(cmd, int(arg))
            elif cmd == "plan" and not busy:
                self.make_plan()
            elif cmd == "start" and not busy:
                self.start()
            elif cmd == "pause" and self.state in (NAVIGATE, SETTLE, SCAN):
                self.pause()
            elif cmd == "resume" and self.state == PAUSED:
                self.publish("resuming")
                self.go_next()
            elif cmd == "stop" and busy:
                self.finish("interrupted", "stopped by the operator")
            elif busy and cmd in ("spacing", "label", "plan", "start"):
                self.publish(f"'{cmd}' is not possible during a survey (Stop first)")
            else:
                self.get_logger().warn(f"ignored command {msg.data!r} in state {self.state}")
        except (ValueError, OSError) as e:
            self.publish(f"error: {e}")

    def skip(self, cmd, stop_id):
        if self.plan is None:
            raise ValueError("press Plan first")
        if cmd == "unskip":
            if self.state in (NAVIGATE, SETTLE, SCAN):
                raise ValueError("restore a point while idle or paused")
            self.plan.unskip(stop_id)
            self.publish(f"point {stop_id} restored")
        else:
            current = self.state in (NAVIGATE, SETTLE, SCAN, PAUSED) and self.stop_now is not None \
                and self.stop_now.id == stop_id
            if current and self.state == SCAN:
                raise ValueError(f"point {stop_id} is being scanned; it is done in a few seconds")
            self.plan.skip(stop_id)
            self.publish(f"point {stop_id} skipped")
            if current and self.state in (NAVIGATE, SETTLE):
                if self.goal is not None:
                    self.goal.cancel_goal_async()
                    self.goal = None
                self.go_next()                  # drive on to the next point
        if self.writer is not None:
            self.write_meta()
        self.markers()

    def next_session_id(self):
        """survey_001, survey_002, ...: one more than the highest number already in sessions_dir."""
        used = [int(m.group(1)) for d in (self.sessions_dir.iterdir() if self.sessions_dir.exists() else [])
                if (m := re.fullmatch(r"survey_(\d+)", d.name))]
        return f"survey_{max(used, default=0) + 1:03d}"

    def make_plan(self):
        if self.waypoints_file:
            wps, meta = load_waypoints(self.waypoints_file)
            self.spacing = float(meta.get("spacing_m", self.spacing))
            source = f"loaded {self.waypoints_file}"
        else:
            grid = load_map_yaml(self.map_yaml)
            # start = the map origin (where mapping started): the same map and spacing give
            # exactly the same points every run (repeatability experiments)
            wps = generate_waypoints(grid, self.spacing, self.clearance, (0.0, 0.0))
            source = f"{self.spacing:g} m grid on {Path(self.map_yaml).name}"
        self.wps = wps
        self.plan = SurveyPlan.from_waypoints(wps, self.max_nav)
        self.state = IDLE
        n = len(self.plan.stops)
        self.publish(f"{n} points planned ({source})" if n else "no points: check the map / spacing")
        self.markers()
        return n

    def start(self):
        if self.plan is None or self.state == DONE:
            if not self.make_plan():
                return
        if not self.plan.stops:
            return
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self.publish("cannot start: Nav2 is not running")
            return
        if not self.scanner.wait_for_server(timeout_sec=2.0):
            self.publish("cannot start: the WiFi scanner is not running")
            return
        if self.plan.current() is None:
            self.publish("cannot start: every point is skipped")
            return
        sid = self.label or self.next_session_id()
        self.session_dir = self.sessions_dir / sid
        if self.session_dir.exists():
            self.publish(f"cannot start: session '{sid}' already exists")
            return
        self.writer = SessionWriter(self.session_dir, sid, self.floor, self.spacing)
        # points skipped before the start are left out of the session and of plan/ (so a repeat
        # run from plan/waypoints.json leaves them out too)
        active = [s for s in self.plan.stops if s.status != SKIPPED]
        for s in active:
            self.writer.add_waypoint(s.id, s.x, s.y)
        keep = {s.id for s in active}
        save_waypoints(self.session_dir / "plan", [w for w in self.wps if w.id in keep],
                       self.spacing, self.clearance)
        self.copy_map()
        self.meta = {"session_id": sid, "floor": self.floor, "map_yaml": self.map_yaml,
                     "spacing_m": self.spacing, "clearance_m": self.clearance,
                     "dwell_s": self.dwell, "target_ssids": self.targets,
                     "settle": {"lin_tol": self.settle.lin_tol, "ang_tol": self.settle.ang_tol,
                                "hold_s": self.settle.hold_s, "timeout_s": self.settle_timeout},
                     "max_nav_attempts": self.max_nav, "close_enough_m": self.close_enough,
                     "start_unix": time.time(),
                     "scanner_messages": []}
        self.get_logger().info(f"survey {sid}: {len(self.plan.stops)} points -> {self.session_dir}")
        self.pause_requested = False
        self.go_next()

    def copy_map(self):
        try:
            info = yaml.safe_load(open(self.map_yaml))
            dst = self.session_dir / "map"
            dst.mkdir(parents=True, exist_ok=True)
            shutil.copy(self.map_yaml, dst / Path(self.map_yaml).name)
            img = Path(self.map_yaml).parent / info["image"]
            shutil.copy(img, dst / img.name)
        except (OSError, KeyError, yaml.YAMLError) as e:
            self.get_logger().warn(f"map not copied into the session: {e}")

    def pause(self):
        if self.state == SCAN:
            self.pause_requested = True
            self.publish("pausing after this scan")
            return
        if self.state == NAVIGATE and self.goal is not None:
            self.goal.cancel_goal_async()
        self.goal = None
        self.state = PAUSED
        self.publish("paused (Resume drives on to the same point)")

    # ---- the stop-and-scan loop ---------------------------------------------------------
    def go_next(self):
        self.stop_now = self.plan.current()
        if self.stop_now is None:
            self.finish("complete", "survey finished")
            return
        s = self.stop_now
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = s.x, s.y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(s.yaw / 2), math.cos(s.yaw / 2)
        self.state = NAVIGATE
        self.publish(f"driving to WP-{s.id:03d}")
        self.markers()
        self.nav.send_goal_async(goal).add_done_callback(lambda f, s=s: self.on_nav_accepted(f, s))

    def on_nav_accepted(self, future, stop):
        handle = future.result()
        if self.state != NAVIGATE or stop is not self.stop_now:
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.nav_failed(stop, "goal rejected")
            return
        self.goal = handle
        handle.get_result_async().add_done_callback(lambda f, s=stop: self.on_nav_result(f, s))

    def on_nav_result(self, future, stop):
        status = future.result().status
        self.goal = None
        if self.state != NAVIGATE or stop is not self.stop_now:
            return                                   # paused or stopped meanwhile
        near = None
        if status != GoalStatus.STATUS_SUCCEEDED:
            pose = self.pose()
            if pose is not None:
                d = math.hypot(pose[0] - stop.x, pose[1] - stop.y)
                if d <= self.close_enough:
                    near = d
        if status == GoalStatus.STATUS_SUCCEEDED or near is not None:
            if near is not None:
                stop.notes.append(f"Nav2 stopped {near * 100:.0f} cm from the point; scanned there")
                self.get_logger().warn(f"WP-{stop.id:03d}: Nav2 gave up {near * 100:.0f} cm away; "
                                       "close enough, scanning here")
            self.plan.arrived(stop, time.time())
            self.settle.reset()
            self.settle_t0 = time.monotonic()
            self.state = SETTLE
            self.publish(f"at WP-{stop.id:03d}, waiting until still")
        else:
            self.nav_failed(stop, "Nav2 could not reach it" if status == GoalStatus.STATUS_ABORTED
                            else f"navigation ended with status {status}")

    def nav_failed(self, stop, reason):
        again = self.plan.nav_failed(stop, reason)
        self.get_logger().warn(f"WP-{stop.id:03d}: {reason}" +
                               ("; trying once more" if again else "; marked inaccessible"))
        self.markers()
        self.go_next()

    def on_odom(self, msg):
        t = msg.twist.twist
        self.settle.update(time.monotonic(), math.hypot(t.linear.x, t.linear.y), t.angular.z)

    def tick(self):
        if self.state != SETTLE:
            return
        waited = time.monotonic() - self.settle_t0
        if self.settle.settled() or waited >= self.settle_timeout:
            if not self.settle.settled():
                self.stop_now.notes.append(f"not still after {waited:.0f} s; scanned anyway")
            self.scan(self.stop_now)

    def scan(self, stop):
        self.state, self.scan_elapsed = SCAN, 0.0
        self.scan_pose = self.pose()               # where the robot stands for this scan
        goal = ScanAtWaypoint.Goal()
        goal.dwell_s = float(self.dwell)
        self.publish(f"scanning WP-{stop.id:03d} for {self.dwell:g} s")
        self.markers()
        self.scanner.send_goal_async(goal, feedback_callback=self.on_scan_feedback) \
            .add_done_callback(lambda f, s=stop: self.on_scan_accepted(f, s))

    def on_scan_feedback(self, fb):
        self.scan_elapsed = fb.feedback.elapsed_s

    def on_scan_accepted(self, future, stop):
        handle = future.result()
        if not handle.accepted:
            self.scan_error(stop, "scanner rejected the request")
            return
        handle.get_result_async().add_done_callback(lambda f, s=stop: self.on_scan_result(f, s))

    def on_scan_result(self, future, stop):
        if self.state != SCAN or stop is not self.stop_now:
            return                                   # stopped meanwhile
        wrapped = future.result()
        res = wrapped.result
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or res is None:
            self.scan_error(stop, f"the scan failed (status {wrapped.status})")
            return
        x, y, yaw = self.scan_pose or (stop.x, stop.y, stop.yaw)
        beacons = [raw_to_beacon(r) for r in res.raw]
        n = self.writer.add_beacons(stop.id, round(x, 3), round(y, 3), round(yaw_deg(yaw), 1), beacons)
        best = best_ap(res.aps, self.targets)
        self.plan.scanned(stop, time.time(), x, y, yaw_deg(yaw), n, len(res.aps), best)
        if res.message:
            stop.notes.append(res.message)
            if "cannot tune" in res.message and res.message not in self.meta["scanner_messages"]:
                self.meta["scanner_messages"].append(res.message)
        self.get_logger().info(f"WP-{stop.id:03d}: {n} beacons, {len(res.aps)} APs"
                               + (f", best {best}" if best else ""))
        self.write_meta()
        if self.pause_requested:
            self.pause_requested = False
            self.state = PAUSED
            self.publish(f"WP-{stop.id:03d} scanned; paused")
            self.markers()
            return
        self.go_next()

    def scan_error(self, stop, reason):
        stop.notes.append(reason)
        self.state = PAUSED
        self.publish(f"paused: {reason} (check the scanner, then Resume)")

    def finish(self, status, text):
        if self.goal is not None:
            self.goal.cancel_goal_async()
            self.goal = None
        if self.writer is not None:
            note = self.writer.finish(status)
            self.meta["end_unix"] = time.time()
            self.write_meta()
            text += f": {note['record_count']} records in {self.session_dir}"
            self.writer = None
        self.state = DONE
        self.publish(text)
        self.markers()

    def write_meta(self):
        if self.session_dir is None:
            return
        meta = dict(self.meta, **self.plan.to_meta())
        (self.session_dir / "survey_meta.json").write_text(json.dumps(meta, indent=1))

    # ---- helpers ------------------------------------------------------------------------
    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
            return t.translation.x, t.translation.y, _yaw(t.rotation)
        except Exception as e:
            self.get_logger().warn(f"no map pose ({e}); logging the planned position")
            return None

    def publish(self, text):
        if text is not None:
            self.last_text = text
            self.get_logger().info(text)
        parts = [self.state]
        if self.plan is not None and self.plan.stops:
            c = self.plan.counts()
            parts.append(f"point {self.plan.position()}/{len(self.plan.stops)}"
                         f" (scanned {c[SCANNED]}, inaccessible {c[INACCESSIBLE]}, skipped {c[SKIPPED]})")
            if self.state == SCAN:
                parts.append(f"scan {self.scan_elapsed:.0f}/{self.dwell:g} s")
            if self.state in (NAVIGATE, SETTLE, SCAN):
                eta = self.plan.eta_s(time.time())
                if eta is not None:
                    parts.append(f"about {math.ceil(eta / 60)} min left")
            last = next((s for s in sorted(self.plan.stops, key=lambda s: s.t_done or 0, reverse=True)
                         if s.status == SCANNED), None)
            if last is not None and last.best:
                parts.append(f"last WP-{last.id:03d}: {last.best}")
        parts.append(f"spacing {self.spacing:g} m | dwell {self.dwell:g} s")
        if self.session_dir is not None and self.state != IDLE:
            parts.append(f"session {self.session_dir.name}")
        elif self.state in (IDLE, DONE):
            try:
                parts.append(f"next session {self.label or self.next_session_id()}")
            except OSError:
                pass
        parts.append(self.last_text)
        self.status_pub.publish(String(data=" | ".join(parts)))

    def markers(self):
        out = MarkerArray()
        out.markers.append(Marker(action=Marker.DELETEALL))
        if self.plan is None:
            self.marker_pub.publish(out)
            return
        stamp = self.get_clock().now().to_msg()
        colours = {PENDING: (0.75, 0.75, 0.75), SCANNED: (0.2, 0.55, 1.0), INACCESSIBLE: (0.9, 0.2, 0.2),
                   SKIPPED: (0.15, 0.15, 0.15)}
        for s in self.plan.stops:
            m = Marker()
            m.header.frame_id, m.header.stamp = "map", stamp
            m.ns, m.id, m.type, m.action = "stops", s.id, Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = s.x, s.y, 0.01
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.14
            m.scale.z = 0.02
            current = s is self.stop_now and self.state in (NAVIGATE, SETTLE, SCAN, PAUSED)
            r, g, b = (0.2, 0.9, 0.3) if current else colours[s.status]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.9
            out.markers.append(m)
            t = Marker()
            t.header.frame_id, t.header.stamp = "map", stamp
            t.ns, t.id, t.type, t.action = "labels", s.id, Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = s.x, s.y + 0.12, 0.1
            t.pose.orientation.w = 1.0
            t.scale.z = 0.12
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = str(s.id)
            out.markers.append(t)
        self.marker_pub.publish(out)


def main():
    rclpy.init()
    node = SurveyManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.writer is not None:
            node.finish("interrupted", "shut down during a survey")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
