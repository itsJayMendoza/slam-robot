"""Settle check: the scan timer starts only after the robot has been still for a while."""


class SettleDetector:
    """Feed it odometry speeds; settled() is True once both stay under the limits for hold_s."""

    def __init__(self, lin_tol=0.01, ang_tol=0.02, hold_s=1.0):
        self.lin_tol, self.ang_tol, self.hold_s = lin_tol, ang_tol, hold_s
        self._still_since = None
        self._last_t = None

    def reset(self):
        self._still_since = None
        self._last_t = None

    def update(self, t, v_lin, v_ang):
        self._last_t = t
        if abs(v_lin) <= self.lin_tol and abs(v_ang) <= self.ang_tol:
            if self._still_since is None:
                self._still_since = t
        else:
            self._still_since = None

    def settled(self):
        return (self._still_since is not None and self._last_t is not None
                and self._last_t - self._still_since >= self.hold_s)
