"""Lap timing and collision counting from poses. No ROS imports."""
import math

JUMP_M = 1.0        # a larger step between two samples is a teleport, not driving
PAUSE_GAP_S = 0.2   # odometry stops while the sim is paused; don't count that time
COLLISION_GAP_S = 1.0


class LapTimer:

    def __init__(self, half_width=1.5, min_lap_m=5.0):
        self.half_width = half_width
        self.min_lap_m = min_lap_m
        self.line = None  # (x, y, yaw); crossed in the +yaw direction
        self.laps = []
        self.collisions = []
        self._clock = 0.0
        self._prev = None  # (stamp, x, y)
        self._last_hit = -math.inf
        self.abort()

    def abort(self):
        """Drop the lap in progress, e.g. after the car was moved."""
        self._started = None
        self._back = 0
        self._dist = 0.0
        self._lap_hits = 0
        self._prev = None

    def set_line(self, line):
        self.line = line
        self.abort()

    def clear(self):
        self.laps = []
        self.collisions = []
        self.abort()

    @property
    def current(self):
        return None if self._started is None else self._clock - self._started

    @property
    def last(self):
        return self.laps[-1]['time'] if self.laps else None

    @property
    def best(self):
        return min((lap['time'] for lap in self.laps), default=None)

    def update(self, stamp, x, y):
        """Feed one pose. Returns True when a lap was completed."""
        prev, self._prev = self._prev, (stamp, x, y)
        if prev is None:
            return False
        dt = stamp - prev[0]
        step = math.hypot(x - prev[1], y - prev[2])
        if step > JUMP_M or dt < 0:
            self.abort()
            self._prev = (stamp, x, y)
            return False
        if dt > PAUSE_GAP_S:
            dt = 0.0
        before = self._clock
        self._clock += dt
        self._dist += step

        frac, forward = self._crossing(prev, x, y)
        if frac is None:
            return False
        if not forward:
            self._back += 1  # has to be undone before a forward crossing counts again
            return False
        at = before + frac * dt
        if self._started is None:
            self._begin(at)
            return False
        if self._back:
            self._back -= 1
            return False
        if self._dist < self.min_lap_m:
            return False
        self.laps.append({'n': len(self.laps) + 1, 'time': round(at - self._started, 3),
                          'collisions': self._lap_hits})
        self._begin(at)
        return True

    def hit(self, x, y):
        """Register a collision sample. Returns True when it is a new collision."""
        fresh = self._clock - self._last_hit > COLLISION_GAP_S
        self._last_hit = self._clock
        if fresh:
            self._lap_hits += 1
            self.collisions.append([round(x, 3), round(y, 3)])
        return fresh

    def _begin(self, at):
        self._started = at
        self._back = 0
        self._dist = 0.0
        self._lap_hits = 0

    def _crossing(self, prev, x, y):
        """(fraction of the step, forward?), or (None, None) without a crossing."""
        if self.line is None:
            return None, None
        lx, ly, yaw = self.line
        c, s = math.cos(yaw), math.sin(yaw)

        def local(px, py):
            dx, dy = px - lx, py - ly
            return c * dx + s * dy, -s * dx + c * dy
        a0, l0 = local(prev[1], prev[2])
        a1, l1 = local(x, y)
        if (a0 <= 0.0) == (a1 <= 0.0):
            return None, None
        frac = -a0 / (a1 - a0)
        if abs(l0 + frac * (l1 - l0)) > self.half_width:
            return None, None
        return frac, a1 > a0
