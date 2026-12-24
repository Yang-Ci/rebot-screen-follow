"""Bounded J4 support reduction near the screen's motor zero."""

from math import isfinite, radians


class J4ReturnDamper:
    """Reduce positive feedforward only for observed travel away from zero.

    Use the same encoder sample as gravity. Measuring the excursion from
    the closest approach avoids treating ordinary tracking lag as rebound.
    All angles are radians, timestamps monotonic seconds, torques Nm.
    """

    WINDOW_S = .50
    DEADBAND = radians(.03)
    MAX_TRIM_NM = .08
    MAX_FRACTION = .05
    MAX_RATE_NM_S = .6
    FILTER_S = .050

    def __init__(self):
        self.stamp = None
        self.closest = self.filtered = 0.
        self.trim = self.peak = 0.

    def apply(self, support, target, actual, stamp):
        if not all(map(isfinite, (support, target, actual, stamp))):
            raise ValueError('J4 回零反馈无效')
        cap = min(self.MAX_TRIM_NM, self.MAX_FRACTION * max(0., support))
        if self.stamp is None:
            self.closest = self.filtered = actual
            self.stamp = stamp
        dt = stamp - self.stamp
        if dt > 0.:
            self.stamp = stamp
            if dt > .040:
                # Do not infer velocity or rebound across a feedback gap.
                self.closest = self.filtered = actual
            self.closest = min(self.closest, actual)
            # Filtered velocity, without differentiating two quantized positions.
            velocity = (actual - self.filtered) / (self.FILTER_S + dt)
            self.filtered += dt * velocity
            excursion = actual - max(0., target, self.closest) - self.DEADBAND
            desired = 0.
            if excursion > 0. and abs(target) <= radians(.15) and actual <= radians(1.):
                # 12 Nm/rad for the observed excursion and 1 Nm·s/rad for
                # outward motion. Suppress the velocity term inside the deadband.
                desired = min(cap, 12. * excursion + max(0., velocity))
            step = self.MAX_RATE_NM_S * min(dt, .01)
            self.trim += max(-step, min(step, desired - self.trim))
        self.trim = min(self.trim, cap)
        self.peak = max(self.peak, self.trim)
        return support - self.trim
