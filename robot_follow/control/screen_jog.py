"""Keyboard translation along HOME forward or the robot base's vertical axis."""
import math

import numpy as np

from robot_follow.control.boundary_home import workspace_braking
from robot_follow.control.kinematics import solve_joint_velocity
from robot_follow.runtime.screen_jog import MAX_JOG_SPEED_CM_S, MIN_JOG_SPEED_CM_S


_MODES = {1: 'jog_forward', -1: 'jog_back', 5: 'jog_up', -5: 'jog_down'}


class JogMotion:
    def __init__(self):
        # The selected HOME is fixed for this controller session.
        self.home_axis = None
        self.reset()

    def reset(self):
        self.axis = None
        self.rotation = None
        self.speed = 0.
        self.elapsed = 0.
        self.mode = ''
        self.limit_reason = ''

    def forward_axis(self, context):
        if self.home_axis is None:
            # Compute this once from the selected HOME, including calibrated
            # joint offsets. A preceding vertical move must not replace it.
            _, rotation, _ = context.compute_tcp_fk_and_jacobian(context.robot, context.home_joint_pos)
            axis = rotation @ context.t_tcp_camera[:3, 2]
            if not np.isfinite(axis).all() or abs(np.linalg.norm(axis) - 1.) > 1e-5:
                raise RuntimeError('HOME 前进方向无效')
            self.home_axis = axis
        return self.home_axis

    def begin(self, context, direction):
        if direction not in _MODES:
            raise RuntimeError('屏幕移动方向无效')
        if abs(direction) == 5:
            self.axis = np.array([0., 0., 1.])
            speed = .04
        else:
            speed = getattr(context, 'jog_speed_m_s', .04)
            if not MIN_JOG_SPEED_CM_S / 100. <= speed <= MAX_JOG_SPEED_CM_S / 100.:
                raise RuntimeError('屏幕前后速度无效')
            self.axis = self.forward_axis(context)
        self.max_speed = min(speed, context.max_vel_cart)
        self.stationary = np.flatnonzero(abs(self.axis) <= 1e-10)
        if self.stationary.size:
            # Reuse the fixed columns while this key is held.
            self.rhs = np.empty((6, 1 + self.stationary.size))
            self.rhs[:, 1:] = np.eye(6)[:, self.stationary]
        self.direction = direction
        self.mode = _MODES[direction]

    def update(self, rotation, dt, max_accel, turning):
        if self.limit_reason:
            return 0.
        # Re-anchor after a turn so drift correction cannot undo face tracking.
        if turning:
            self.rotation = None
        elif self.rotation is None:
            self.rotation = rotation.copy()
        # Round both ends of the acceleration ramp without increasing its
        # peak. Releasing the key still cancels translation immediately.
        accel = min(.25, max_accel)
        rise = self.max_speed / accel
        ease = min(.06, rise)
        self.elapsed += dt
        t = self.elapsed
        if t < ease:
            speed = accel*t*t/(2.*ease)
        elif t < rise:
            speed = accel*(t - .5*ease)
        else:
            speed = self.max_speed - accel*max(0., rise+ease-t)**2/(2.*ease)
        self.speed = math.copysign(speed, self.direction)
        return self.speed

    def solve(self, jacobian, twist, settings):
        """Keep intentionally stationary base axes fixed under damped IK."""
        if not self.stationary.size:
            return solve_joint_velocity(jacobian, twist, settings)
        # Ordinary DLS leaves a tiny lateral velocity, enough to trip a wall
        # during a vertical lift. Impose A dq = 0 for these translation rows
        # using the same damped solve for the motion and constraint responses.
        self.rhs[:, 0] = twist
        solution = solve_joint_velocity(jacobian, self.rhs, settings)
        dq, response = solution[:, 0], solution[:, 1:]
        a = jacobian[self.stationary]
        multiplier = np.linalg.lstsq(a @ response, a @ dq, rcond=1e-8)[0]
        return dq - response @ multiplier

    def check_direction(self, settings, tcp, actual, velocity, reason):
        """Latch a blocked or off-axis jog until the key is released."""
        # Probe the intended direction as well, so ramp-up cannot creep past
        # the boundary by repeatedly tapping the same key.
        if not reason:
            probe = math.copysign(max(.06, self.max_speed), self.speed)
            _, reason = workspace_braking(tcp, actual, self.axis * probe, settings)
        axial = float(velocity @ self.axis)
        if (reason or axial * self.speed <= 0.
                or np.linalg.norm(velocity - axial * self.axis) > .25 * abs(axial)):
            self.mode = 'jog_limit'
            self.limit_reason = reason or 'IK 方向偏差'
            self.speed = 0.
            return False
        return True
