"""Face orientation and keyboard translation for a display on J6."""
import math

import numpy as np

from robot_follow.control.kinematics import (compute_damped_pseudoinverse, compute_manipulability,
                                             compute_orientation_error)
from robot_follow.control.screen_jog import JogMotion
from robot_follow.control.screen_roll import ScreenRoll
from robot_follow.control.table_safety import MIN_JOINT6_HEIGHT_M


FACE_GRACE_S = .150


class ScreenFollow:
    def __init__(self, trigger_deg):
        self.trigger = math.radians(trigger_deg)
        self.holding = False
        self.translation = JogMotion()
        self.roll = ScreenRoll()
        self.reset()

    def reset(self):
        self.roll.reset_motion()
        self.jog = 0
        self.translation.reset()
        self._forget_track()
        self.omega = np.zeros(3)

    def _forget_track(self):
        self.pending = self.started = self.stamp = self.last_outside = None
        self.error = self.previous = None

    def update(self, point, stamp, dt, speed_limit):
        """Use frame time for confirmation and servo time for the speed ramp."""
        if self.stamp is not None and stamp - self.stamp > FACE_GRACE_S:
            # Forget the target without clearing velocity. The same acceleration
            # limit as a normal stop applies until the arm is stationary.
            self._forget_track()
        if point is None:
            if self.started is not None:
                # Never accelerate or confirm a new turn from missing frames.
                return self.omega
        elif self.stamp is None or stamp > self.stamp:
            x, y, z = point
            radius = math.hypot(x, y)
            # Shortest rotation from optical +Z to the measured camera ray.
            raw = np.array([-y, x, 0.]) * (math.atan2(radius, z) / max(radius, 1e-9))
            if self.previous is not None and np.linalg.norm(raw - self.previous) > math.radians(9):
                # Reconfirm the new direction while ramping the previous motion down.
                self.pending = self.started = self.error = None
            self.previous = raw
            if self.error is None:
                self.error = raw
            else:
                self.error += (raw - self.error) * (1 - math.exp(-(stamp - self.stamp) / .09))
            self.stamp = stamp
            if self.started is None:
                # Let a brief wobble straddle the outer circle. A fresh filtered
                # observation outside it is still required to start a move.
                angle = np.linalg.norm(self.error)
                if angle >= self.trigger and np.linalg.norm(raw) >= self.trigger - math.radians(1.5):
                    self.last_outside = stamp
                    if self.pending is None:
                        self.pending = stamp
                    elif stamp - self.pending >= .25:
                        self.started = stamp
                        self.pending = None
                elif (angle < self.trigger - math.radians(1.5) or self.last_outside is None
                      or stamp - self.last_outside > .12):
                    self.pending = None
            elif np.linalg.norm(self.error) <= self.trigger / 4:
                self.started = self.pending = None
            elif stamp - self.started > 6.:
                raise RuntimeError('屏幕转向超时，请检查安装方向、限位与相机外参')

        goal = np.zeros(3)
        if self.started is not None:
            goal = self.error * min(1.5, min(speed_limit, math.radians(12)) / np.linalg.norm(self.error))
        delta = goal - self.omega
        self.omega += delta * min(1., math.radians(35) * dt / max(np.linalg.norm(delta), 1e-9))
        return self.omega

    def _hold(self, robot):
        if not self.holding:
            robot.hold()
            self.holding = True
        return 0.

    def tick(self, context, settings, point, stamp, dt, feedback, *, immediate_hold=False,
             face_enabled=True, jog=0):
        robot = context.robot
        if immediate_hold:
            self.reset()
            return self._hold(robot)
        if self.jog == 2 and jog != 2:
            self.reset()
            return self._hold(robot)
        # Key transitions only reset translation. A confirmed turn continues
        # across key presses, reversals and releases.
        switching = jog != self.jog
        if switching:
            self.translation.reset()
            self.jog = jog
        if jog == 2:
            if switching:
                self._forget_track()
                self.omega.fill(0.)
                robot.hold()
                self.holding = False
            q = robot.get_command_pos()
            self._checked_poses(context, settings, q, feedback['actual'])
            return self.roll.tick(robot, q[5], feedback['actual'][5], dt, settings.max_vel_joint)
        if face_enabled and not self.translation.limit_reason:
            self.update(point, stamp, dt, settings.max_vel_angular)
        else:
            self._forget_track()
            self.omega.fill(0.)
        turning = np.any(self.omega)
        if not turning and (not jog or switching):
            return self._hold(robot)

        fk = context.compute_tcp_fk_and_jacobian
        if jog and self.translation.axis is None:
            # Use this controller session's selected HOME, including the
            # calibrated joint offsets. Never substitute the current pose.
            _, home_rotation, _ = fk(robot, context.home_joint_pos)
            axis = home_rotation @ context.t_tcp_camera[:3, 2]
            if not np.isfinite(axis).all() or abs(np.linalg.norm(axis) - 1.) > 1e-5:
                raise RuntimeError('HOME 前进方向无效')
            self.translation.axis = axis
        q = robot.get_command_pos()
        tcp, rotation, jacobian, actual = self._checked_poses(context, settings, q, feedback['actual'])
        twist = np.zeros(6)
        camera = rotation @ context.t_tcp_camera[:3, :3]
        twist[3:] = camera @ self.omega
        if jog:
            speed = self.translation.update(rotation, dt, context.max_vel_cart, settings.max_accel,
                                            jog, turning)
            if not speed:
                return self._hold(robot)
            twist[:3] = self.translation.axis * speed
            if not turning:
                twist[3:] = 3. * compute_orientation_error(rotation, self.translation.rotation)
        damping = settings.damping_base
        manip = compute_manipulability(jacobian)
        if settings.damping_adaptive and manip < settings.manipulability_threshold:
            damping *= 1 + (settings.manipulability_threshold - manip) * 100
            twist *= max(settings.min_manipulability_speed_scale, manip / settings.manipulability_threshold)
        dq = compute_damped_pseudoinverse(jacobian, damping) @ twist
        if not np.isfinite(dq).all():
            raise RuntimeError('屏幕 IK 输出无效')
        if jog:
            dq = self.translation.guard(robot, settings, tcp, actual, q, feedback['actual'], jacobian, dq)
            if not np.any(dq):
                self._forget_track()
                self.omega.fill(0.)
                return self._hold(robot)
        # Apply the joint cap to the guarded solve. This keeps the tighter
        # bound without multiplying two independent velocity limits.
        dq /= max(1., np.max(np.abs(dq)) / min(settings.max_vel_joint, math.radians(15)))
        self.holding = False
        robot.joint_vel_cmd(dq)
        return float(np.linalg.norm(dq))

    @staticmethod
    def _checked_poses(context, settings, q, measured):
        robot, fk = context.robot, context.compute_tcp_fk_and_jacobian
        tcp, rotation, jacobian = fk(robot, q)
        actual, _, _ = fk(robot, measured)
        for position in (tcp, actual):
            if (not np.isfinite(position).all() or position[2] <= MIN_JOINT6_HEIGHT_M
                    or np.any(position < settings.workspace_min) or np.any(position > settings.workspace_max)
                    or np.linalg.norm(position[:2]) > settings.workspace_radius):
                raise RuntimeError('屏幕跟随超出工作区或触发桌面保护')
        return tcp, rotation, jacobian, actual
