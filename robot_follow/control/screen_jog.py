"""Manual W/S translation along the selected HOME's forward axis."""
import math

import numpy as np

from robot_follow.control.boundary_home import workspace_braking
from robot_follow.control.table_safety import limit_downward_velocity


class JogMotion:
    def __init__(self):
        # The selected HOME is fixed for this controller session.
        self.axis = None
        self.reset()

    def reset(self):
        self.rotation = None
        self.speed = 0.
        self.mode = ''
        self.limit_reason = ''

    def update(self, rotation, dt, max_speed, max_accel, direction, turning):
        if self.limit_reason:
            return 0.
        # Re-anchor after a turn so drift correction cannot undo face tracking.
        if turning:
            self.rotation = None
        elif self.rotation is None:
            self.rotation = rotation.copy()
        self.speed = direction * min(.04, max_speed, abs(self.speed) + min(.25, max_accel)*dt)
        self.mode = 'jog_forward' if direction > 0 else 'jog_back'
        return self.speed

    def guard(self, robot, settings, tcp, actual, q, measured, jacobian, dq):
        """Scale the whole solved velocity, preserving the requested direction."""
        velocity = jacobian[:3] @ dq
        scale, wall = workspace_braking(tcp, actual, velocity, settings)
        # A low speed during ramp-up must not bypass a boundary that stopped
        # the previous command, even after releasing and pressing the key again.
        if not wall:
            _, wall = workspace_braking(tcp, actual, self.axis * math.copysign(
                .06, self.speed), settings)
        downward, floor = limit_downward_velocity(velocity[2], tcp[2], actual[2])
        reason = wall or ('桌面高度' if floor or (velocity[2] < 0. and downward/velocity[2] < .05) else '')
        if velocity[2] < 0.:
            scale = min(scale, downward/velocity[2])
        for angles in (q, measured):
            gaps = np.where(dq > 0., robot.q_max-angles, angles-robot.q_min)
            for index, (gap, speed) in enumerate(zip(gaps, abs(dq))):
                if speed > 1e-6:
                    if gap <= math.radians(.6):
                        scale = 0.
                    else:
                        scale = min(scale, (gap-math.radians(.5))/(speed*.30))
                    if scale < .05 and not reason:
                        reason = f'J{index+1}关节限位'
        axial = float(velocity @ self.axis)
        if (wall or floor or scale < .05 or axial*self.speed <= 0.
                or np.linalg.norm(velocity-axial*self.axis) > .25*abs(axial)):
            self.mode = 'jog_limit'
            self.limit_reason = reason or 'IK 方向偏差'
            self.speed = 0.
            return np.zeros(6)
        return dq*scale
