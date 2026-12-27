"""Face orientation and keyboard translation for a display on J6."""
import math

import numpy as np

from robot_follow.control.kinematics import compute_orientation_error, solve_joint_velocity
from robot_follow.control.screen_jog import JogMotion
from robot_follow.control.screen_limits import guard_screen_motion
from robot_follow.control.screen_roll import ScreenRoll
from robot_follow.control.table_safety import MIN_JOINT6_HEIGHT_M


FACE_GRACE_S = .150  # explicit zero-face frame only
CONFIRM_GAP_S = .240  # evidence between fresh frames, never a motion lease


class ScreenFollow:
    def __init__(self, trigger_deg):
        self.trigger = math.radians(trigger_deg)
        self.holding = False
        self.translation = JogMotion()
        self.roll = ScreenRoll()
        self.reset()

    def reset(self):
        self.limit_reason = ''
        self.roll.reset_motion()
        self.jog = 0
        self.translation.reset()
        self.reset_turn()

    def reset_turn(self):
        """Changing subjects must not inherit a previous turn or disrupt W/S."""
        self._forget_track()
        self.omega = np.zeros(3)

    def _forget_track(self):
        self.pending = self.started = self.stamp = self.last_outside = None
        self.error = self.previous = None
        self.outside_frames = 0
        self.missed = False
        self.interval = 0.
        self.accel = 0.

    def update(self, point, stamp, dt, speed_limit, *, fresh_for=None):
        """Use frame time for confirmation and servo time for the speed ramp."""
        gap = FACE_GRACE_S if point is None or self.missed else CONFIRM_GAP_S
        if self.stamp is not None and stamp - self.stamp > gap:
            # Forget the target without clearing velocity. The same acceleration
            # limit as a normal stop applies until the arm is stationary.
            self._forget_track()
        if point is None:
            self.missed = True
            if self.started is not None:
                # Never accelerate or confirm a new turn from missing frames.
                return self.omega
        elif self.stamp is None or stamp > self.stamp:
            self.missed = False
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
                self.interval = stamp - self.stamp
                self.error += (raw - self.error) * (1 - math.exp(-self.interval / .09))
            self.stamp = stamp
            if self.started is None:
                # Let a brief wobble straddle the outer circle. A fresh filtered
                # observation outside it is still required to start a move.
                angle = np.linalg.norm(self.error)
                if angle >= self.trigger and np.linalg.norm(raw) >= self.trigger - math.radians(1.5):
                    self.last_outside = stamp
                    if self.pending is None:
                        self.pending = stamp
                        self.outside_frames = 0
                    self.outside_frames += 1
                    if self.outside_frames >= 3 and stamp - self.pending >= .25:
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
        # Sparse streams have silent intervals. Start braking *before* a
        # predictable expiry instead of accelerating into the watchdog.
        max_accel = math.radians(35)
        if fresh_for is not None and self.interval >= .10:
            cap = max_accel * max(0., fresh_for - dt)
            goal *= min(1., cap / max(np.linalg.norm(goal), 1e-9))
        delta = goal - self.omega
        # Ease into acceleration over 60 ms. Never delay a requested stop.
        change = float(np.linalg.norm(delta))
        if float(delta @ self.omega) < 0.:
            self.accel = max_accel
        else:
            self.accel = min(max_accel, self.accel + max_accel * dt / .060)
        if change <= self.accel * dt:
            self.omega[:] = goal
            self.accel = 0.
        else:
            self.omega += delta * (self.accel * dt / change)
        return self.omega

    def _hold(self, robot):
        if not self.holding:
            robot.hold()
            self.holding = True
        return 0.

    def tick(self, context, settings, point, stamp, dt, feedback, *, immediate_hold=False,
             face_enabled=True, jog=0, awaiting_frame=False, fresh_for=None, assist=None):
        robot = context.robot
        self.limit_reason = ''
        if immediate_hold:
            self.reset()
            return self._hold(robot)
        if self.jog == 2 and jog != 2:
            self.reset()
            return self._hold(robot)
        # W/S may turn towards a face. A vertical move holds its starting
        # orientation and requires fresh face confirmation after release.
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
            commanded, measured = self._checked_poses(context, settings, q, feedback)
            geometry = getattr(context, 'screen_geometry', None)
            def check_path(target):
                return geometry.check_roll(((commanded, q[5]), (measured, feedback['actual'][5])), target)
            return self.roll.tick(robot, q[5], feedback['actual'][5], dt, settings.max_vel_joint,
                                  check_path=check_path if geometry else None)
        if face_enabled and abs(jog) != 5 and not self.translation.limit_reason:
            self.update(point, stamp, dt, settings.max_vel_angular, fresh_for=fresh_for)
        else:
            # A silent interval is different from an invalid observation.
            # Preserve only confirmation history between slow fresh frames.
            if (not awaiting_frame or abs(jog) == 5 or self.translation.limit_reason
                    or self.missed or self.stamp is None or not 0 <= stamp-self.stamp <= CONFIRM_GAP_S):
                self._forget_track()
            self.omega.fill(0.)
            self.accel = 0.
        turning = np.any(self.omega)
        if not turning and (not jog or switching):
            return self._hold(robot)

        if jog and self.translation.axis is None:
            self.translation.begin(context, jog)
            if assist is not None:
                self.translation.max_speed = min(assist.max_speed, self.translation.max_speed)
        q = robot.get_command_pos()
        commanded, measured = self._checked_poses(context, settings, q, feedback)
        tcp, rotation, jacobian = commanded
        actual = measured[0]
        if assist is not None and not assist.within_travel(tcp, actual):
            return self._hold(robot)
        twist = np.zeros(6)
        camera = rotation @ context.t_tcp_camera[:3, :3]
        twist[3:] = camera @ self.omega
        if jog:
            speed = self.translation.update(rotation, dt, settings.max_accel, turning)
            if not speed:
                return self._hold(robot)
            twist[:3] = self.translation.axis * speed
            if not turning:
                twist[3:] = 3. * compute_orientation_error(rotation, self.translation.rotation)
            dq = self.translation.solve(jacobian, twist, settings)
        else:
            dq = solve_joint_velocity(jacobian, twist, settings)
        if not np.isfinite(dq).all():
            raise RuntimeError('屏幕 IK 输出无效')
        dq, velocity, reason = guard_screen_motion(
            robot, settings, q, feedback['actual'], tcp, actual, jacobian, dq,
            optical_axis=None if jog else camera[:, 2])
        geometry = getattr(context, 'screen_geometry', None)
        if geometry is not None and not reason:
            scale, reason = geometry.guard((commanded, measured), dq)
            dq *= scale
        if jog:
            if not self.translation.check_direction(settings, tcp, actual, velocity, reason):
                self._forget_track()
                self.omega.fill(0.)
                return self._hold(robot)
        elif reason or not np.any(dq):
            self.limit_reason = reason or 'IK 方向不可达'
            self.omega.fill(0.)
            return self._hold(robot)
        # Apply the joint cap to the guarded solve. This keeps the tighter
        # bound without multiplying two independent velocity limits.
        dq /= max(1., np.max(np.abs(dq)) / min(settings.max_vel_joint, math.radians(15)))
        self.holding = False
        robot.joint_vel_cmd(dq)
        return float(np.linalg.norm(dq))

    @staticmethod
    def _checked_poses(context, settings, q, feedback):
        robot, fk = context.robot, context.compute_tcp_fk_and_jacobian
        tcp, rotation, jacobian = fk(robot, q)
        measured_pose = feedback.get('tcp_pose')
        if measured_pose is None:
            measured_pose = fk(robot, feedback['actual'])
        actual = measured_pose[0]
        for position in (tcp, actual):
            if (not np.isfinite(position).all() or position[2] <= MIN_JOINT6_HEIGHT_M
                    or np.any(position < settings.workspace_min) or np.any(position > settings.workspace_max)
                    or np.linalg.norm(position[:2]) > settings.workspace_radius):
                raise RuntimeError('屏幕跟随超出工作区或触发桌面保护')
        return (tcp, rotation, jacobian), measured_pose
