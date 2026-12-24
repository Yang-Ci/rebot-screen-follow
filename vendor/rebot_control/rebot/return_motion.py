"""Joint-space return planning. No I/O, wall clock or motor state."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .config import ReturnZeroConfig


def minimum_jerk(progress: float) -> float:
    """Quintic interpolation with zero velocity and acceleration at both ends."""
    s = max(0., min(1., progress))
    return s**3 * (10. + s * (-15. + 6. * s))


@dataclass(frozen=True)
class ReturnPlan:
    start: tuple[float, ...]
    speed_deg_s: float
    handoff_steps: int
    arm_steps: int
    gripper_steps: int

    @classmethod
    def build(cls, start, config: ReturnZeroConfig, hz, *, thermal, handoff=None):
        speed = config.max_speed_deg_s
        if thermal:
            speed = min(speed, config.thermal_max_speed_deg_s)

        def steps(distance_rad, minimum_s):
            # Peak derivative of minimum_jerk is 15/8 at the midpoint.
            duration = max(minimum_s, 1.875 * math.degrees(distance_rad) / speed)
            return max(2, math.ceil(hz * duration))

        arm = gripper = steps(max(map(abs, start)), config.min_time_s)
        if len(start) == 7 and not thermal:
            arm = steps(max(map(abs, start[:6])), config.min_time_s)
            gripper = steps(abs(start[6]), config.min_time_s)
        transition = 0
        if handoff is not None:
            distance = max(abs(q - prev) for q, prev in zip(start[:6], handoff, strict=True))
            transition = steps(distance, .5)
        return cls(tuple(start), speed, transition, arm, gripper)

    @property
    def motion_steps(self):
        return max(self.arm_steps, self.gripper_steps)

    def samples(self):
        """Transfer support at the measured pose before starting the move."""
        if self.handoff_steps:
            for tick in range(self.handoff_steps + 1):
                yield list(self.start), minimum_jerk(tick / self.handoff_steps)
        for tick in range(1, self.motion_steps + 1):
            remaining = 1. - minimum_jerk(tick / self.arm_steps)
            positions = [q * remaining for q in self.start]
            if self.arm_steps != self.gripper_steps:
                positions[6] = self.start[6] * (1. - minimum_jerk(tick / self.gripper_steps))
            yield positions, 1.
