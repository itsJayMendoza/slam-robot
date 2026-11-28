"""Patrol node: drive a route of points clicked in RViz, in order, optionally in a loop.

    ros2 run slam_robot_waypoints patrol        (navigation.launch.py starts it)

In:  /patrol/add_pose (RViz "2D Goal Pose" arrow, PoseStamped)  adds a point with that heading
     /clicked_point (RViz "Publish Point")  adds a point without a heading
     /patrol/command (std_msgs/String)      start | stop | undo | clear | loop_on | loop_off
     /amcl_pose                             where the robot is (heading toward the first point)
Out: /patrol/status (String), /patrol/markers (MarkerArray), NavigateToPose goals to Nav2.

Only plain message types cross to the laptop, so a Jazzy laptop can drive a Humble robot.
The route is saved to `route_file` on every change and loaded at start.
"""
import math
import os

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .patrol import Route

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Patrol(Node):
    def __init__(self):
        super().__init__("patrol")
        self.route_file = os.path.expanduser(
            self.declare_parameter("route_file", "~/maps/patrol_route.yaml").value)
        self.route = Route.load(self.route_file)
        self.running = False
        self.goal_handle = None
        self.robot_xy = None
        self.missed = 0
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.status_pub = self.create_publisher(String, "patrol/status", LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, "patrol/markers", LATCHED)
        self.create_subscription(PoseStamped, "patrol/add_pose", self.on_pose_click, 10)
        self.create_subscription(PointStamped, "clicked_point", self.on_point, 10)
        self.create_subscription(String, "patrol/command", self.on_command, 10)
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_pose, 10)
        self.publish("ready" + (f", {len(self.route.points)} points loaded" if self.route.points else ""))

    # ---- inputs -------------------------------------------------------------------------
    def on_pose(self, msg):
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def in_map(self, msg):
        if msg.header.frame_id in ("map", "/map"):
            return True
        self.get_logger().warn(f"point in frame {msg.header.frame_id!r} ignored (set Fixed Frame to map)")
        return False

    def on_point(self, msg):
        if self.in_map(msg):
            self.route.add(msg.point.x, msg.point.y)
            self.changed(f"point {len(self.route.points)} added ({msg.point.x:.2f}, {msg.point.y:.2f})")

    def on_pose_click(self, msg):
        if self.in_map(msg):
            p, q = msg.pose.position, msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.route.add(p.x, p.y, yaw)
            self.changed(f"point {len(self.route.points)} added ({p.x:.2f}, {p.y:.2f}, "
                         f"{math.degrees(yaw):.0f} deg)")

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == "start":
            self.start()
        elif cmd == "stop":
            self.stop("stopped")
        elif cmd == "undo":
            self.route.undo()
            self.changed("last point removed")
        elif cmd == "clear":
            self.stop(None)
            self.route.clear()
            self.changed("route cleared")
        elif cmd in ("loop_on", "loop_off"):
            self.route.loop = cmd == "loop_on"
            self.changed("loop " + ("on" if self.route.loop else "off"))
        else:
            self.get_logger().warn(f"unknown command {cmd!r}")

    # ---- driving ------------------------------------------------------------------------
    def start(self):
        if not self.route.points:
            self.publish("no points: drag arrows with 2D Goal Pose in RViz")
            return
        if self.running:
            return
        if self.route.index >= len(self.route.points):
            self.route.restart()
        if not self.nav.wait_for_server(timeout_sec=2.0):
            self.publish("Nav2 is not running (navigate_to_pose not available)")
            return
        self.running = True
        self.missed = 0
        self.send()

    def stop(self, text):
        self.running = False
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if text:
            self.publish(text)

    def send(self):
        i = self.route.index
        x, y, _ = self.route.points[i]
        yaw = self.route.heading(i, self.robot_xy)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.publish(f"driving to point {i + 1}")
        self.markers()
        self.nav.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        handle = future.result()
        if not self.running:
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.running = False
            self.publish("Nav2 rejected the goal")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        self.goal_handle = None
        if not self.running or status == GoalStatus.STATUS_CANCELED:
            return
        i = self.route.index
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"reached point {i + 1} (lap {self.route.lap})")
        else:
            self.missed += 1
            self.get_logger().warn(f"could not reach point {i + 1} (lap {self.route.lap}), skipping it")
        if self.route.advance():
            self.markers()
            self.send()
        else:
            self.running = False
            self.route.index = len(self.route.points)
            self.markers()
            self.publish("route finished" + (f", {self.missed} point(s) missed" if self.missed else ""))

    # ---- outputs ------------------------------------------------------------------------
    def changed(self, text):
        self.route.save(self.route_file)
        self.markers()
        self.publish(text)

    def publish(self, text):
        n = len(self.route.points)
        state = "RUNNING" if self.running else "idle"
        detail = (f" | point {min(self.route.index + 1, n)}/{n}, lap {self.route.lap}" if self.running
                  else f" | {n} points")
        msg = f"{state}{detail} | loop {'on' if self.route.loop else 'off'} | {text}"
        self.status_pub.publish(String(data=msg))
        self.get_logger().info(msg)

    def markers(self):
        out = MarkerArray()
        out.markers.append(Marker(action=Marker.DELETEALL))
        stamp = self.get_clock().now().to_msg()
        pts = self.route.points

        def marker(mid, kind, ns):
            m = Marker()
            m.header.frame_id, m.header.stamp = "map", stamp
            m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        if len(pts) > 1:
            line = marker(0, Marker.LINE_STRIP, "route")
            line.scale.x = 0.02
            line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.8, 0.2, 0.9
            line.points = [Point(x=p[0], y=p[1], z=0.02) for p in pts]
            if self.route.loop:
                line.points.append(line.points[0])
            out.markers.append(line)
        for i, (x, y, _) in enumerate(pts):
            # arrow in the heading the robot will arrive with
            yaw = self.route.heading(i, self.robot_xy) if (i > 0 or pts[i][2] is not None) else None
            if yaw is None:
                dot = marker(i, Marker.SPHERE, "points")
                dot.scale.x = dot.scale.y = dot.scale.z = 0.12
            else:
                dot = marker(i, Marker.ARROW, "points")
                dot.scale.x, dot.scale.y, dot.scale.z = 0.25, 0.05, 0.05
                dot.pose.orientation.z, dot.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = x, y, 0.03
            nxt = self.running and i == self.route.index
            dot.color.r, dot.color.g, dot.color.b, dot.color.a = (
                (0.2, 0.9, 0.3, 1.0) if nxt else (1.0, 0.8, 0.2, 1.0))
            out.markers.append(dot)
            label = marker(i, Marker.TEXT_VIEW_FACING, "labels")
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y + 0.12, 0.1
            label.scale.z = 0.15
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = str(i + 1)
            out.markers.append(label)
        self.marker_pub.publish(out)


def main():
    rclpy.init()
    node = Patrol()
    node.markers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop(None)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
