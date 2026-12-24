"""Translation-only moving equilibrium for eye-in-hand Cartesian impedance."""
from bisect import bisect_left
from collections import deque
import time

import numpy as np

from robot_follow.control.boundary_home import workspace_braking
from robot_follow.control.gravity_sender import GravitySender, gravity_model_parameters
from robot_follow.control.kinematics import compute_orientation_error
from robot_follow.control.table_safety import MIN_JOINT6_HEIGHT_M, limit_downward_velocity

STIFFNESS = np.array([55., 50., 55., 3., 3., 3.])
DAMPING = np.array([15., 15., 15., .7, .7, .7])
HARDWARE_KD = np.array([.5, .8, .8, .25, .20, .15])
TASK_LIMITS = np.array([2.0, 2.5, 2.0, .8, .8, .6])
TASK_LIMIT = float(np.max(TASK_LIMITS))
MAX_SPEED = .04
MAX_ACCEL = .10
# Short palm dropouts keep pursuing the last validated goal with fading speed.
LOSS_GRACE_S = .35
# First-order smoothing of the reference velocity command (jerk softening).
SMOOTH_TAU_S = .06
# LK-bridged / frozen-depth frames may only nudge the goal by this much.
DEGRADED_MAX_STEP_M = .04
JUMP_M = .06
MAX_CACHE_BACKSTEP_S = .001
MAX_CACHE_JITTER_RAD = np.deg2rad(.05)
MAX_OBS_AHEAD_S = .025
NATIVE_VEL_TAU_S = .012
HANDOFF_TOLERANCE_RAD = np.deg2rad(5.0)


class CompliantPause(RuntimeError):
    """Recoverable interaction or workspace pause during compliant follow."""


def bounded(vector, limit):
    return vector * min(1., limit / max(np.linalg.norm(vector), 1e-12))


def feedback_fault(reason, previous_stamp, stamp, previous_q, q):
    changes = ' '.join(f'J{i}={value:+.6f}' for i, value in enumerate(np.rad2deg(q - previous_q), 1))
    return RuntimeError(
        f'{reason} | prev_s={previous_stamp:.9f} now_s={stamp:.9f} '
        f'dt_ms={(stamp - previous_stamp) * 1000:+.6f} delta_deg: {changes}')


class PalmSpring:
    def __init__(self, position, rotation, *, goal_median=False):
        self.reference = position.copy()
        self.rotation = rotation.copy()
        self.goal = position.copy()
        self.velocity = np.zeros(3)
        self.desired = np.zeros(3)
        self.last_sequence = None
        self.candidate = None
        self.confirmations = 0
        self.in_deadband = True
        self.goal_median = bool(goal_median)
        self.recent = deque(maxlen=3)
        self.rejected = 0

    def reset_goal(self):
        """Stop pursuing: the goal collapses onto the current reference."""
        self.goal = self.reference.copy()
        self.candidate = None
        self.confirmations = 0
        self.in_deadband = True
        self.recent.clear()

    def observe(self, point, position, rotation, transform, depth, sequence, deadband, hysteresis=1.5,
                *, quality='trusted', degraded_max_step=DEGRADED_MAX_STEP_M):
        """Fold one camera frame into the goal.

        quality: 'trusted' = fresh 2D + depth; 'bridged' = optical-flow pixel;
        'frozen' = fresh 2D with held depth (only lateral information is used).
        Degraded frames never relocate the goal and may only move it a little.
        """
        if sequence == self.last_sequence:
            return False
        self.last_sequence = sequence
        # Both the actual palm and desired viewing offset include the wrist
        # mount translation. These offsets rotate differently during deflection.
        mount, axes = transform[:3, 3], transform[:3, :3]
        palm = position + rotation @ (mount + axes @ point)
        goal = palm - self.rotation @ (mount + axes[:, 2] * depth)
        if quality == 'frozen':
            # Held depth carries no range information: keep the previous goal
            # along the capture-time optical axis and accept only lateral motion.
            optical = rotation @ axes[:, 2]
            goal = goal + optical * float((self.goal - goal) @ optical)
        distance = np.linalg.norm(goal - self.goal)
        if quality != 'trusted':
            if distance > degraded_max_step:
                self.rejected += 1
                return False
        elif distance > JUMP_M:
            if self.candidate is None or np.linalg.norm(goal - self.candidate) > .025:
                self.confirmations = 0
            self.candidate = goal
            self.confirmations += 1
            if self.confirmations < 3:
                self.rejected += 1
                return False
            # A confirmed relocation starts a fresh median window.
            self.recent.clear()
        self.candidate = None
        self.confirmations = 0
        if self.goal_median:
            # Median-of-3 rejects isolated single-frame spikes (≈1 frame lag).
            self.recent.append(goal)
            if len(self.recent) == self.recent.maxlen:
                goal = np.median(np.asarray(self.recent), axis=0)
            distance = np.linalg.norm(goal - self.goal)
        threshold = deadband * max(1., float(hysteresis)) if self.in_deadband else deadband * .5
        if distance > threshold:
            self.goal = goal
            self.in_deadband = False
        return True

    def advance(self, position, dt, tracking, speed, accel, settings, gain_world, smooth_tau=0.):
        desired = bounded(gain_world @ (self.goal - self.reference), speed) if tracking else np.zeros(3)
        # Keep a sustained disturbance from winding the reference farther away.
        error = self.reference - position
        if np.linalg.norm(error) > .05 and desired @ error > 0.:
            desired -= error * ((desired @ error) / (error @ error))
        if tracking and smooth_tau > 0. and dt > 0.:
            # Soften command onsets/reversals; stopping stays accel-limited only.
            self.desired += -np.expm1(-dt / smooth_tau) * (desired - self.desired)
            desired = self.desired
        else:
            self.desired = desired.copy()
        velocity = self.velocity + bounded(desired - self.velocity, accel * dt)
        scale, boundary = workspace_braking(self.reference, position, velocity, settings)
        velocity *= scale
        velocity[2], below = limit_downward_velocity(velocity[2], self.reference[2], position[2])
        if below:
            raise CompliantPause('柔顺跟随触及桌面高度下限')
        if desired[2] < 0 and min(self.reference[2], position[2]) <= MIN_JOINT6_HEIGHT_M + .01:
            boundary = '桌面下限'
        self.velocity = velocity
        self.reference += velocity * dt
        deadband = getattr(settings, 'position_deadband', .01)
        if (not tracking or (np.linalg.norm(self.goal - self.reference) <= deadband * .5
                             and np.linalg.norm(self.velocity) < .005)):
            self.in_deadband = True
        return boundary

    def torque(self, position, rotation, jac, qd, *,
               stiffness=STIFFNESS, damping=DAMPING, task_limits=TASK_LIMITS):
        limits = np.broadcast_to(np.asarray(task_limits, dtype=float), (6,))
        error = np.r_[self.reference - position, compute_orientation_error(rotation, self.rotation)]
        relative = jac @ qd - np.r_[self.velocity, np.zeros(3)]
        for part, floor in ((relative[:3], .004), (relative[3:], .025)):
            part *= max(0., 1. - floor / max(np.linalg.norm(part), 1e-12))
        # Saturate the spring wrench before adding damping so large deflections
        # preserve restoring direction without starving viscous braking on release.
        spring_task = jac.T @ (stiffness * error)
        spring_scale = min(1., 1. / max(float(np.max(np.abs(spring_task) / limits)), 1e-12))
        damping_task = -(jac.T @ (damping * relative))
        return np.clip(spring_task * spring_scale + damping_task, -limits, limits)


class CompliantFollow:
    """One policy on the existing MIT sender. The servo worker owns transitions."""
    def __init__(self, context, settings=None):
        self.ctx = context
        self.robot = context.robot
        self.arm = self.robot.io.arm
        gravity_scale = getattr(settings, 'compliant_gravity_scale', None)
        self.gravity, self.limits = gravity_model_parameters(self.robot, scale=gravity_scale)
        self.sender = GravitySender(self.arm, max_age=.10)
        self.kp = np.array([m.kp for m in self.arm.config.motors[:6]], dtype=float)
        self.kd = np.array([m.kd for m in self.arm.config.motors[:6]], dtype=float)
        self.stiffness = np.array(getattr(settings, 'compliant_stiffness', STIFFNESS), dtype=float)
        self.damping = np.array(getattr(settings, 'compliant_damping', DAMPING), dtype=float)
        self.compliant_kd = np.minimum(
            np.array(getattr(settings, 'compliant_hardware_kd', HARDWARE_KD), dtype=float),
            self.kd)
        self.task_limits = np.array(getattr(settings, 'compliant_task_limits', TASK_LIMITS), dtype=float)
        self.max_speed = float(getattr(settings, 'compliant_max_speed', MAX_SPEED))
        self.max_accel = float(getattr(settings, 'compliant_max_accel', MAX_ACCEL))
        self.loss_grace_s = max(0., float(getattr(settings, 'compliant_loss_grace_s', LOSS_GRACE_S)))
        self.smooth_tau_s = max(0., float(getattr(settings, 'compliant_smooth_tau_s', SMOOTH_TAU_S)))
        self.goal_median = bool(getattr(settings, 'compliant_goal_median', True))
        self.degraded_max_step = float(getattr(settings, 'compliant_degraded_max_step', DEGRADED_MAX_STEP_M))
        self.last_tracked = None
        self.spring = None
        self.history = deque(maxlen=64)
        self.qd = np.zeros(6)
        self.last_control_row = None

    def tick(self, sample, settings, point, seq, obs_time, recovery_weight, quality='trusted'):
        now = time.monotonic()
        q, stamp = sample['actual'], sample['time']
        if (sample['source'] != 'cache' or not 0 <= now - stamp <= .040
                or self.sender.fault.is_set()):
            raise RuntimeError('柔顺跟随需要新鲜六轴缓存反馈')
        if np.any(q < self.robot.q_min) or np.any(q > self.robot.q_max):
            raise CompliantPause('实测关节越过跟随软限位')
        p, rotation, jac = self.ctx.compute_tcp_fk_and_jacobian(self.robot, q)
        if not all(np.isfinite(v).all() for v in (p, rotation, jac)):
            raise RuntimeError('柔顺跟随运动学输出无效')
        if (p[2] <= MIN_JOINT6_HEIGHT_M or np.any(p < settings.workspace_min - .05)
                or np.any(p > settings.workspace_max + .05)
                or np.linalg.norm(p[:2]) > settings.workspace_radius + .05):
            raise CompliantPause('实测 TCP 超出跟随工作区')
        if self.spring is None:
            if self.arm.motor_count != 7 or len(self.arm.motors) != 7:
                raise RuntimeError('柔顺跟随需要六轴及夹爪的 RS 配置')
            self.spring = PalmSpring(p, rotation, goal_median=self.goal_median)
            self.last_tracked = None
            axes = rotation @ self.ctx.t_tcp_camera[:3, :3]
            self.gain_world = (axes * self.ctx.lambda_gain_xyz) @ axes.T
            self.start_q = q.copy()
            self.start = stamp
            self.hold = self.robot.get_command_pos()
            if np.max(np.abs(self.hold - q)) > np.deg2rad(3.5):
                raise CompliantPause('进入柔顺跟随时保持指令与实测姿态偏差过大')
            self.qd.fill(0.)
        weight = float(np.clip((stamp - self.start) / .6, 0., 1.))
        if weight < 1. and np.max(np.abs(q - self.start_q)) > np.deg2rad(2.):
            raise CompliantPause('建立重力支撑期间关节偏移超过 2°')
        dt = 0.
        raw_velocity = sample.get('velocity')
        has_native_vel = (raw_velocity is not None
                          and np.asarray(raw_velocity, dtype=float).shape == (6,)
                          and np.all(np.isfinite(raw_velocity)))
        if self.history:
            prev_stamp, prev_q = self.history[-1]
            dt = stamp - prev_stamp
            if not 0 <= dt <= .1 or (dt == 0 and not np.array_equal(q, prev_q)):
                # The oldest-axis timestamp can regress slightly while another axis updates.
                # Keep the last packet and its original freshness deadline until time advances.
                if -MAX_CACHE_BACKSTEP_S < dt <= 0 and np.all(np.abs(q - prev_q) <= MAX_CACHE_JITTER_RAD):
                    return '', dict(self.last_control_row, reference_tracking=0,
                                    error='六轴缓存轻微乱序，沿用上一有效帧')
                raise feedback_fault('柔顺反馈间隔异常', prev_stamp, stamp, prev_q, q)
            if dt:
                if np.any(np.abs(q - prev_q) > settings.max_vel_joint * dt + np.deg2rad(.5)):
                    raise feedback_fault('实测关节速度或反馈跳变超出跟随范围', prev_stamp, stamp, prev_q, q)
                if has_native_vel:
                    vel = np.asarray(raw_velocity, dtype=float)
                    self.qd += -np.expm1(-dt / NATIVE_VEL_TAU_S) * (vel - self.qd)
                elif not (dt < MAX_CACHE_BACKSTEP_S and np.all(np.abs(q - prev_q) <= MAX_CACHE_JITTER_RAD)):
                    raw = (q - prev_q) / dt
                    self.qd += -np.expm1(-dt / .04) * (raw - self.qd)
        elif has_native_vel:
            self.qd = np.asarray(raw_velocity, dtype=float).copy()
        if dt or not self.history:
            self.history.append((stamp, q.copy()))

        tracking = point is not None and 0 <= now - obs_time <= settings.target_stale_s
        if tracking and self.spring.last_sequence != seq:
            # Reconstruct the wrist pose at capture time. Reusing a frame with
            # the newest wrist pose would turn arm motion into apparent palm motion.
            if self.history[0][0] <= obs_time <= stamp:
                index = bisect_left(self.history, obs_time, key=lambda item: item[0])
                b, capture = self.history[index]
                if b > obs_time:
                    a, before = self.history[index - 1]
                    capture = before + (capture - before) * ((obs_time - a) / (b - a))
                pc, rc, _ = self.ctx.compute_tcp_fk_and_jacobian(self.robot, capture)
                if self.last_tracked is not None and now - self.last_tracked > .10:
                    self.spring.recent.clear()   # old pre-dropout samples must not vote
                self.spring.observe(point, pc, rc, self.ctx.t_tcp_camera, self.ctx.desired_depth,
                                    seq, settings.position_deadband,
                                    getattr(settings, 'deadband_hysteresis', 1.5),
                                    quality=quality, degraded_max_step=self.degraded_max_step)
            elif stamp < obs_time <= stamp + MAX_OBS_AHEAD_S:
                # Frame arrived slightly ahead of the oldest-axis cache stamp.
                # Keep tracking smoothly until the next tick catches up.
                tracking = self.spring.last_sequence is not None
            else:
                tracking = False
        if tracking:
            self.last_tracked = now
        # Brief dropouts (motion blur, LK/depth hiccups, a finger crossing the
        # palm) keep pursuing the last validated goal; speed fades to zero over
        # the grace window so a real loss still ends in a calm hold.
        lost_for = (now - self.last_tracked) if self.last_tracked is not None else float('inf')
        coasting = (not tracking and self.loss_grace_s > 0. and lost_for <= self.loss_grace_s
                    and self.spring.last_sequence is not None)
        fade = 1.
        if coasting:
            x = 1. - lost_for / self.loss_grace_s
            fade = x * x * (3. - 2. * x)
        if not tracking and not coasting and point is None:
            self.spring.reset_goal()
        weight = weight * weight * (3. - 2. * weight)
        boundary = self.spring.advance(p, dt, (tracking or coasting) and weight == 1.,
                                       min(self.max_speed, self.ctx.max_vel_cart) * recovery_weight * fade,
                                       min(self.max_accel, settings.max_accel), settings, self.gain_world,
                                       smooth_tau=self.smooth_tau_s)
        task = self.spring.torque(p, rotation, jac, self.qd,
                                  stiffness=self.stiffness, damping=self.damping,
                                  task_limits=self.task_limits)
        # Taper only the task torque into either joint stop within 3 degrees.
        gap = np.where(task < 0., q - self.robot.q_min, self.robot.q_max - q)
        task *= np.clip(gap / np.deg2rad(3.), 0., 1.)
        gravity = self.gravity(q)
        torque = gravity + task
        if (not np.isfinite(torque).all() or np.any(np.abs(gravity) > self.limits)
                or np.any(np.abs(torque) > self.limits)):
            raise RuntimeError('柔顺前馈超出模型力矩范围')
        self.sender.publish(dict(position=self.hold + weight * (q - self.hold),
                                 torque=weight * torque, kp=(1. - weight) * self.kp,
                                 kd=(1. - weight) * self.kd + weight * self.compliant_kd), stamp)
        if not self.sender.attached:
            self.sender.attach()
        self.arm.set_joint_angle(7, self.robot.get_gripper_deg())
        row = dict(tcp=p.tolist(), reference_tracking=int(tracking), joint_speed=float(np.linalg.norm(self.qd)),
                   task_peak_nm=float(weight * np.max(np.abs(task))),
                   tracking_error_m=float(np.linalg.norm(p - self.spring.reference)),
                   coasting=int(coasting), obs_quality=quality if tracking else '',
                   goal_rejects=self.spring.rejected)
        for axis, ref, actual, goal in zip('xyz', self.spring.reference, p, self.spring.goal):
            row[f'ref_{axis}_m'], row[f'tcp_{axis}_m'] = float(ref), float(actual)
            row[f'goal_{axis}_m'] = float(goal)
        if coasting:
            row['error'] = f'手掌短暂丢失，沿最后目标缓行（{lost_for * 1000:.0f} ms）'
        self.last_control_row = row
        return boundary if tracking else '', row

    def close(self):
        try:
            if self.sender.attached and not self.robot.is_stopping() and not self.sender.fault.is_set():
                # Transfer support to the SDK position hold at the measured pose.
                # Refresh feedback on every packet; faults fall back to the last hold.
                pos, tau, kp, kd = self.sender.last_sent or self.sender.snapshot[1:]
                hold, _ = self.robot.read_recent_joint_positions()
                if np.max(np.abs(pos - hold)) > HANDOFF_TOLERANCE_RAD:
                    raise CompliantPause('柔顺交接时关节偏差过大')
                start = time.monotonic()
                while not self.robot.is_stopping():
                    actual, stamp = self.robot.read_recent_joint_positions()
                    if self.sender.fault.is_set():
                        raise RuntimeError('柔顺交接发送器异常')
                    if np.max(np.abs(actual - hold)) > HANDOFF_TOLERANCE_RAD:
                        raise CompliantPause('柔顺交接位置反馈异常')
                    w = min(1., (time.monotonic() - start) / .3)
                    self.sender.publish(dict(position=pos + w * (hold - pos), torque=(1. - w) * tau,
                                             kp=kp + w * (self.kp - kp), kd=kd + w * (self.kd - kd)), stamp)
                    if w == 1.:
                        break
                    time.sleep(.01)
        finally:
            if self.sender.attached:
                self.sender.finish_return()
            self.sender.last_sent = None
            self.history.clear()
            self.last_control_row = None
            self.last_tracked = None
            self.spring = None
