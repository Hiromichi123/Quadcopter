"""Causal horizontal setpoint adjustment for the isolated H25 SITL experiment.

All inputs are local Point-LIO measurements or previous velocity commands.
The aim reference, dwell check, altitude, and yaw belong to the caller.
"""

from collections import deque
import math


def limit(xy, radius):
    scale = min(1.0, radius / max(1e-12, math.hypot(*xy)))
    return tuple(scale * x for x in xy)


class Approach:
    def __init__(self, *, position=0.8, damping=0.55, compensate=True):
        self.kp = position
        self.lead = 0.055
        self.kd = damping
        self.compensate = compensate
        self.reset()

    def reset(self):
        self.history = deque(maxlen=40)
        self.last = None
        self.filtered = None
        self.bias = (0.0, 0.0)
        self.offset = (0.0, 0.0)

    def update(self, t, error, v, previous_command):
        if any(len(a) != 2 for a in (error, v, previous_command)) or not all(
            math.isfinite(x) for x in (t, *error, *v, *previous_command)
        ):
            raise ValueError("invalid local aim input")
        if self.last is not None and t < self.last:
            raise ValueError("aim time reversal")
        if self.last is not None and t == self.last:
            return self.offset
        if (
            self.last is None
            or round(t * 1_000_000_000) - round(self.last * 1_000_000_000) > 100_000_000
        ):
            self.reset()
            self.last = t
            self.filtered = tuple(v)
            return self.offset
        dt = t - self.last
        self.history.append(
            (self.last, t, tuple(previous_command), tuple(error), tuple(v))
        )
        self.last = t
        while self.history and self.history[0][1] < t - 0.92:
            self.history.popleft()
        alpha = 1 - math.exp(-dt / 0.06)
        self.filtered = tuple(x + alpha * (y - x) for x, y in zip(self.filtered, v))
        # Fit from response to known commands only. Estimate the unexplained
        # velocity offset over a window with the observed transport delay.
        start = next(
            (r for r in self.history if r[1] >= self.history[0][0] + 0.16 - 1e-6), None
        )
        if self.compensate and start and t - start[1] >= 0.32:
            _, s, _, old_error, old_v = start
            total = [0.0, 0.0]
            for a, b, u, _, _ in self.history:
                weight = max(0.0, min(b, t - 0.16) - max(a, s - 0.16))
                for j in (0, 1):
                    total[j] += u[j] * weight
            raw = limit(
                [
                    (
                        (v[j] - old_v[j] + 1.8 * (old_error[j] - error[j])) / 1.9
                        - total[j]
                    )
                    / (t - s)
                    for j in (0, 1)
                ],
                0.055,
            )
            gain = 1 - math.exp(-dt / 0.17)
            self.bias = tuple(x + gain * (y - x) for x, y in zip(self.bias, raw))
        # Existing C++ FlightSystem has horizontal proportional gain 2.0.
        wanted = limit(
            [
                (self.kp * x - self.kd * y - z) / 2.0
                for x, y, z in zip(limit(error, self.lead), self.filtered, self.bias)
            ],
            0.032,
        )
        step = limit(
            [x - y for x, y in zip(wanted, self.offset)], min(0.012, 0.24 * dt)
        )
        self.offset = tuple(x + y for x, y in zip(self.offset, step))
        return self.offset

    def steer(self, t, reference, position, v, previous_command, center):
        if any(
            len(v) != 2 or not all(map(math.isfinite, v))
            for v in (reference, position, center)
        ):
            raise ValueError("invalid local coordinates")
        if not all(abs(a - b) < 0.245 for a, b in zip(reference, center)):
            raise ValueError("aim outside cell")
        error = [a - b for a, b in zip(reference, position)]
        shift = self.update(t, error, v, previous_command)
        # Keep the unchanged verification point and project only the
        # commanded offset into the same cell. Clip towards zero.
        self.offset = tuple(
            min(max(0.24499 - d, 0), max(min(-0.24499 - d, 0), x))
            for d, x in zip((a - b for a, b in zip(reference, center)), shift)
        )
        return self.offset
