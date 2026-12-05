"""Command timeout and ramping. Pure logic: no machine imports.

Times are millisecond ticks. On the Pico pass time.ticks_diff as `diff` so the
wrap-around of ticks_ms() is handled; on a PC the default subtraction is fine.
"""


def _sub(a, b):
    return a - b


class CommandWatchdog:
    """Expires when no valid command has arrived for timeout_ms.

    Starts expired: the motors stay off until the Pi sends its first command.
    """

    def __init__(self, timeout_ms, diff=_sub):
        self.timeout_ms = timeout_ms
        self.diff = diff
        self.last_ms = None
        self.timeouts = 0
        self._tripped = True

    def feed(self, now_ms):
        self.last_ms = now_ms
        self._tripped = False

    def expired(self, now_ms):
        if self.last_ms is None:
            return True
        return self.diff(now_ms, self.last_ms) > self.timeout_ms

    def check(self, now_ms):
        """True exactly once at the moment the watchdog trips (to report TIMEOUT)."""
        if not self._tripped and self.expired(now_ms):
            self._tripped = True
            self.timeouts += 1
            return True
        return False


class SlewLimiter:
    """Limits how fast a command may change, to spare TT gearboxes and avoid
    battery brown-outs on sudden reversals. Stopping is NOT ramped: the caller
    sets the value to 0 directly on stop/timeout."""

    def __init__(self, per_s):
        self.per_s = per_s

    def step(self, current, target, dt_ms):
        if dt_ms <= 0:
            return current
        max_step = self.per_s * dt_ms / 1000.0
        delta = target - current
        if delta > max_step:
            return current + max_step
        if delta < -max_step:
            return current - max_step
        return target
