"""Survey bookkeeping, no ROS: which stop is next, retries, inaccessible stops, progress and ETA.

The robot visits the stops in order. A stop Nav2 cannot reach is tried once more and then marked
inaccessible (the thesis definition: no valid stop-and-scan waypoint there). The operator can also
skip a stop (for example out of the power cable's reach); skipped is kept apart from inaccessible. Each scanned stop
keeps where the robot really stood (the localized pose), which can differ a few cm from the plan.
"""
import math
from dataclasses import asdict, dataclass, field
from typing import List, Optional

PENDING, SCANNED, INACCESSIBLE, SKIPPED = "pending", "scanned", "inaccessible", "skipped"


@dataclass
class Stop:
    id: int                 # integer waypoint ID (display "WP-007" only in the UI)
    x: float                # planned position, map frame, metres
    y: float
    yaw: float              # planned heading, radians
    status: str = PENDING
    nav_attempts: int = 0  # failed drives so far
    actual: Optional[List[float]] = None   # [x, y, yaw_deg] where the robot stood while scanning
    t_arrived: Optional[float] = None
    t_done: Optional[float] = None
    n_records: int = 0
    n_aps: int = 0
    best: Optional[str] = None             # strongest network heard, for the live display
    notes: List[str] = field(default_factory=list)


class SurveyPlan:
    def __init__(self, stops: List[Stop], max_nav_attempts: int = 2):
        if len({s.id for s in stops}) != len(stops):
            raise ValueError("waypoint IDs must be unique")
        self.stops = stops
        self.max_nav_attempts = max_nav_attempts
        self.t_first_arrival: Optional[float] = None
        self.t_last_done: Optional[float] = None

    @classmethod
    def from_waypoints(cls, waypoints, max_nav_attempts: int = 2):
        """waypoints: objects with id, x, y, yaw (slam_robot_waypoints.generator.Waypoint)."""
        return cls([Stop(int(w.id), float(w.x), float(w.y), float(w.yaw)) for w in waypoints],
                   max_nav_attempts)

    def current(self) -> Optional[Stop]:
        return next((s for s in self.stops if s.status == PENDING), None)

    def find(self, stop_id: int) -> Stop:
        for s in self.stops:
            if s.id == stop_id:
                return s
        raise ValueError(f"there is no point {stop_id}")

    def skip(self, stop_id: int) -> Stop:
        s = self.find(stop_id)
        if s.status != PENDING:
            raise ValueError(f"point {stop_id} is already {s.status}")
        s.status = SKIPPED
        s.notes.append("skipped by the operator")
        return s

    def unskip(self, stop_id: int) -> Stop:
        s = self.find(stop_id)
        if s.status != SKIPPED:
            raise ValueError(f"point {stop_id} is not skipped")
        s.status = PENDING
        s.notes.append("restored by the operator")
        return s

    def nav_failed(self, stop: Stop, reason: str) -> bool:
        """Count a failed drive. Returns True if the stop will be tried again."""
        stop.nav_attempts += 1
        stop.notes.append(f"navigation attempt {stop.nav_attempts} failed: {reason}")
        if stop.nav_attempts >= self.max_nav_attempts:
            stop.status = INACCESSIBLE
            return False
        return True

    def arrived(self, stop: Stop, t: float):
        stop.t_arrived = t
        if self.t_first_arrival is None:
            self.t_first_arrival = t

    def scanned(self, stop: Stop, t: float, x: float, y: float, yaw_deg: float,
                n_records: int, n_aps: int, best: Optional[str]):
        stop.status = SCANNED
        stop.actual = [round(x, 3), round(y, 3), round(yaw_deg, 1)]
        stop.t_done, stop.n_records, stop.n_aps, stop.best = t, n_records, n_aps, best
        self.t_last_done = t

    def counts(self):
        c = {PENDING: 0, SCANNED: 0, INACCESSIBLE: 0, SKIPPED: 0}
        for s in self.stops:
            c[s.status] += 1
        return c

    def position(self) -> int:
        """1-based number of the stop being worked on (or the count when finished)."""
        done = sum(1 for s in self.stops if s.status != PENDING)
        return min(done + 1, len(self.stops))

    def eta_s(self, now: float) -> Optional[float]:
        """Remaining time from the average time per finished stop so far."""
        finished = [s for s in self.stops if s.status in (SCANNED, INACCESSIBLE)]   # took time
        pending = sum(1 for s in self.stops if s.status == PENDING)
        if not finished or self.t_first_arrival is None or pending == 0:
            return None if pending else 0.0
        per_stop = (now - self.t_first_arrival) / len(finished)
        return per_stop * pending

    def completion_time_s(self) -> Optional[float]:
        """Total survey completion time: first arrival to last scan finished."""
        if self.t_first_arrival is None or self.t_last_done is None:
            return None
        return self.t_last_done - self.t_first_arrival

    def to_meta(self) -> dict:
        return {"counts": self.counts(), "completion_time_s": self.completion_time_s(),
                "stops": [asdict(s) for s in self.stops]}


def yaw_deg(yaw_rad: float) -> float:
    """Radians to degrees in [0, 360), counter-clockwise from the map's +x axis."""
    return math.degrees(yaw_rad) % 360.0
