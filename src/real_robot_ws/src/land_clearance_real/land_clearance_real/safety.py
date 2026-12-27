"""ROS-free velocity policy, usable in offline fault-injection tests."""
import math


def limit_planar(x, y, maximum=0.45):
    if (any(isinstance(v, bool) or not math.isfinite(v) for v in (x, y, maximum))
            or not 0 < maximum <= 0.45):
        raise ValueError('finite velocity required; 0 < maximum_speed <= 0.45')
    scale = min(1.0, maximum / max(math.hypot(x, y), 1e-12))
    return x * scale, y * scale


class GuardPolicy:
    def __init__(self, maximum_speed=0.45):
        limit_planar(0., 0., maximum_speed)
        self.maximum_speed = maximum_speed
        self.mode, self.mode_at = 'stop', None
        self.inputs = {}
        self.odom_at = None
        self.speed = self.peak = 0.
        self.bad_frames = 0
        self.braking = False
        self.emergency = False

    def select(self, mode, now):
        mode = mode if mode in ('nav', 'manual', 'stop') else 'stop'
        changed = mode != self.mode
        if changed or mode == 'stop':
            self.inputs.clear()
        self.mode, self.mode_at = mode, now
        return changed or mode == 'stop'

    def command(self, source, values, now):
        # Ignore inactive-source commands, including commands received while stopped.
        if source == self.mode and not self.braking and not self.emergency:
            self.inputs[source] = (now, values)

    def odometry(self, x, y, rotation, now):
        self.odom_at = now
        finite = all(math.isfinite(v) for v in (x, y, rotation))
        self.speed = math.hypot(x, y) if finite else float('nan')
        if finite:
            self.peak = max(self.peak, self.speed)
        self.braking = not finite or self.speed >= 0.49
        if self.braking:
            self.inputs.clear()
            self.bad_frames += 1
            if self.bad_frames >= 3:
                self.emergency = True
        else:
            self.bad_frames = 0
        return self.braking or self.emergency

    @staticmethod
    def fresh(stamp, now, timeout):
        return stamp is not None and 0 <= now - stamp < timeout

    def output(self, now):
        item = self.inputs.get(self.mode)
        if (self.braking or self.emergency or item is None
                or not self.fresh(self.mode_at, now, .3)
                or not self.fresh(self.odom_at, now, .5)
                or not self.fresh(item[0], now, .25)):
            self.inputs.clear()
            return (0., 0., 0.)
        try:
            x, y, z = item[1]
            x, y = limit_planar(x, y, self.maximum_speed)
            if not math.isfinite(z):
                raise ValueError('nonfinite rotation')
            return x, y, max(-.7, min(.7, z))
        except (ValueError, TypeError):
            self.inputs.clear()
            return (0., 0., 0.)
