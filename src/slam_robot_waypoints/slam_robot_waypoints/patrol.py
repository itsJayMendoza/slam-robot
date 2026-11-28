"""Patrol route: points clicked on the map, driven in order, optionally looped. No ROS here.

The route is a list of (x, y, yaw) map points. yaw is the heading dragged in RViz; when it is None
(a point without a heading) the goal faces along the leg that leads to it, so the robot arrives
already pointing onward.
"""
import math
import os

import yaml


class Route:
    def __init__(self, points=None, loop=False):
        self.points = [self._point(*p) for p in (points or [])]
        self.loop = loop
        self.index = 0       # next point to drive to
        self.lap = 1

    @staticmethod
    def _point(x, y, yaw=None):
        return (float(x), float(y), None if yaw is None else float(yaw))

    def add(self, x, y, yaw=None):
        self.points.append(self._point(x, y, yaw))

    def undo(self):
        if self.points:
            self.points.pop()
        self.index = min(self.index, len(self.points))

    def clear(self):
        self.points = []
        self.restart()

    def restart(self):
        self.index = 0
        self.lap = 1

    def heading(self, i, start=None):
        """Yaw for arriving at point i: the dragged heading if it has one, else along the leg from
        the previous point (or from `start` for the first point of the first lap)."""
        x, y, yaw = self.points[i]
        if yaw is not None:
            return yaw
        if i > 0:
            px, py = self.points[i - 1][:2]
        elif self.loop and self.lap > 1 and len(self.points) > 1:
            px, py = self.points[-1][:2]
        elif start is not None:
            px, py = start
        else:
            return 0.0
        if math.hypot(x - px, y - py) < 1e-6:
            return 0.0
        return math.atan2(y - py, x - px)

    def advance(self):
        """Move to the next point. Returns False when the route is finished (no loop)."""
        self.index += 1
        if self.index < len(self.points):
            return True
        if self.loop and self.points:
            self.index = 0
            self.lap += 1
            return True
        return False

    def save(self, path):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w") as f:
            yaml.safe_dump({"loop": self.loop,
                            "points": [list(p if p[2] is not None else p[:2]) for p in self.points]}, f)

    @classmethod
    def load(cls, path):
        if not os.path.exists(path):
            return cls()
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        return cls(data.get("points", []), bool(data.get("loop", False)))
