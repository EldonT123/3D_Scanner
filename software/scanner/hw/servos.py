"""The two axes on the Feetech bus.

TableAxis: velocity mode. The servo position wraps every turn, so the multi-turn count is tracked in
software (poll often while moving) and divided by the 7:1 gear ratio. The angle is relative to when
enable() ran; the rim tags give the absolute angle.
TiltAxis: position mode, angle 0 = arm level (tilt_center ticks).
"""
from .bus import TICKS


class TableAxis:
    def __init__(self, bus, sid, ratio=7.0, direction=-1, speed=1500, tol_deg=0.2,
                 kp=2.0, min_speed=40, settle_s=0.2):
        self.bus, self.id, self.ratio, self.dir = bus, sid, ratio, direction
        self.speed, self.tol, self.kp, self.min_speed, self.settle = speed, tol_deg, kp, min_speed, settle_s
        self.ticks = 0          # unwrapped servo ticks since enable()
        self._last = None

    def enable(self):
        b, i = self.bus, self.id
        b.write(i, "Torque_Enable", 0)
        b.write(i, "Lock", 0)
        b.write(i, "Operating_Mode", 1)
        b.write(i, "Lock", 1)
        b.write(i, "Goal_Velocity", 0)
        b.write(i, "Torque_Enable", 1)
        self._last, self.ticks = b.read(i, "Present_Position"), 0

    def disable(self):
        self.bus.write(self.id, "Goal_Velocity", 0)
        self.bus.write(self.id, "Torque_Enable", 0)

    def update(self):
        p = self.bus.read(self.id, "Present_Position")
        d = (p - self._last + TICKS // 2) % TICKS - TICKS // 2   # shortest way round
        self.ticks += d
        self._last = p

    def angle(self):
        """Table degrees since enable(), from the servo."""
        return self.dir * self.ticks * 360.0 / (TICKS * self.ratio)

    def spin(self, deg_per_s):
        """Turn continuously at this many degrees per second at the plate (sign = direction). Call update()
        at least every second or so while spinning, so the multi-turn count can't miss a wrap."""
        v = deg_per_s * self.ratio * TICKS / 360.0
        self.bus.write(self.id, "Goal_Velocity", int(round(self.dir * v)))

    def stop(self):
        self.bus.write(self.id, "Goal_Velocity", 0)
        self.bus.sleep(self.settle)
        self.update()
        return self.angle()

    def move_to(self, deg, timeout=None):
        b = self.bus
        if timeout is None:   # long or slow moves get longer: 1.5x the time at full speed, plus 15 s
            self.update()
            deg_per_s = self.speed * 360.0 / (TICKS * self.ratio)
            timeout = 1.5 * abs(deg - self.angle()) / deg_per_s + 15.0
        t0 = b.now()
        while True:
            self.update()
            err = deg - self.angle()
            if abs(err) <= self.tol:
                break
            if b.now() - t0 > timeout:
                b.write(self.id, "Goal_Velocity", 0)
                raise TimeoutError(f"table did not reach {deg:.1f} deg (at {self.angle():.1f})")
            err_ticks = abs(err) * self.ratio * TICKS / 360.0
            v = min(self.speed, max(self.min_speed, self.kp * err_ticks))
            b.write(self.id, "Goal_Velocity", int(self.dir * v * (1 if err > 0 else -1)))
            b.sleep(0.01)
        b.write(self.id, "Goal_Velocity", 0)
        b.sleep(self.settle)
        self.update()
        return self.angle()


class TiltAxis:
    def __init__(self, bus, sid, center=2048, direction=1, limits=(-5, 85), speed=600, settle_s=0.3):
        self.bus, self.id, self.center, self.dir = bus, sid, center, direction
        self.limits, self.speed, self.settle = limits, speed, settle_s

    def enable(self):
        b, i = self.bus, self.id
        b.write(i, "Torque_Enable", 0)
        b.write(i, "Lock", 0)
        b.write(i, "Operating_Mode", 0)
        b.write(i, "Lock", 1)
        b.write(i, "Goal_Position", b.read(i, "Present_Position"))   # hold where it is, no jump
        b.write(i, "Goal_Velocity", self.speed)
        b.write(i, "Acceleration", 20)   # gentle start and stop (0 = instant)
        b.write(i, "Torque_Enable", 1)

    def disable(self):
        self.bus.write(self.id, "Torque_Enable", 0)

    def angle(self):
        return self.dir * (self.bus.read(self.id, "Present_Position") - self.center) * 360.0 / TICKS

    def move_to(self, deg, timeout=10.0, tol=0.3, max_fix=10.0, tries=6):
        """Move to `deg` and return the angle reached. The camera's weight makes the arm stop a few degrees
        short of the goal (droop), so once it has stopped, the command is pushed past the goal by the
        shortfall, up to `tries` times and never more than `max_fix` degrees."""
        lo, hi = self.limits
        if not lo <= deg <= hi:
            raise ValueError(f"tilt {deg} outside limits {self.limits}")
        b = self.bus
        base = int(round(self.center + self.dir * deg * TICKS / 360.0))
        lim = int(max_fix * TICKS / 360.0)
        goal = base
        b.write(self.id, "Goal_Position", goal)
        t0 = b.now()
        for _ in range(tries + 1):
            self._wait_still(t0, timeout, deg)
            b.sleep(self.settle)
            err = deg - self.angle()
            if abs(err) <= tol:
                break
            if abs(err) > max_fix:   # still on its way (or blocked): wait, don't correct
                continue
            new = max(base - lim, min(base + lim, goal + int(round(self.dir * err * TICKS / 360.0))))
            if new == goal:
                break
            goal = new
            b.write(self.id, "Goal_Position", goal)
        return self.angle()

    def _wait_still(self, t0, timeout, deg):
        """Wait until the position has stopped changing (not until it equals the goal: droop can stop it short)."""
        b, last, still = self.bus, None, 0
        while still < 5:
            if b.now() - t0 > timeout:
                raise TimeoutError(f"tilt did not settle at {deg:.1f} deg (at {self.angle():.1f})")
            p = b.read(self.id, "Present_Position")
            still = still + 1 if last is not None and abs(p - last) <= 1 else 0
            last = p
            b.sleep(0.02)
