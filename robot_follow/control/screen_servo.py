"""Six-axis screen worker. Hand tracking and J7 are outside this control loop."""
from __future__ import annotations

from collections import deque
import math
import time

import numpy as np

from robot_follow.control.screen_follow import ScreenFollow
from robot_follow.control.screen_distance import DistanceAssist
from robot_follow.control.table_safety import feedback_error
from robot_follow.runtime.control import apply_servo_commands
from robot_follow.runtime.screen_jog import DISTANCE_TARGETS_CM


def camera_roll_rad(rotation, t_tcp_camera):
    """Image roll about optical Z from measured FK, with world +Z pointing up."""
    camera = rotation @ t_tcp_camera[:3, :3]
    x, y = camera[2, :2]
    if not np.isfinite((x, y)).all() or math.hypot(x, y) < .1:
        return None  # No reliable horizon when the camera points up/down.
    return math.atan2(x, -y)


class ScreenFeedback:
    """Validate one sample per tick. A short CAN gap permits hold only."""

    def __init__(self):
        self.last_stamp = None
        self.pose_key = self.pose = None

    def read(self, context, following):
        sampler = context.feedback_sampler
        sample = sampler.snapshot() if sampler is not None else None
        now = time.monotonic()
        fault = sampler.take_motor_fault() if following and hasattr(sampler, 'take_motor_fault') else ''
        reason = feedback_error(sample, now)
        if not following:
            self.last_stamp = None
        if fault:
            return None, f'{fault}，跟随已暂停'
        if not reason and sample.get('source') == 'cache':
            if now - sample['time'] > .040:
                # Same freshness cutoff as ActualFeedbackSampler.snapshot().
                sample, reason = None, '实际关节反馈过期，跟随已暂停'
            elif following:
                self.last_stamp = sample['time']
        if reason:
            if sample is None and self.last_stamp is not None and 0 <= now - self.last_stamp < .100:
                return None, ''
            if sample is None and getattr(sampler, 'last_error', ''):
                reason += f'（{sampler.last_error}）'
            return None, reason if following else ''
        # Pinocchio uses mutable scratch storage. The FK helper returns copies.
        key = (sample['time'], *sample['actual'])
        if key != self.pose_key:
            self.pose = context.compute_tcp_fk_and_jacobian(context.robot, sample['actual'])
            self.pose_key = key
        return dict(sample, tcp_pose=self.pose), ''


def _motion_mode(screen, following, waiting, speed):
    if not following:
        return 'paused'
    if waiting:
        return 'waiting_feedback'
    if screen.roll.mode or screen.translation.mode:
        return screen.roll.mode or screen.translation.mode
    if screen.limit_reason:
        return 'turn_limit'
    if speed:
        return 'following' if screen.started is not None else 'braking'
    return 'confirming' if screen.pending is not None else 'hold'


class ScreenFrameStats:
    """Count distinct frames seen by the servo, not duplicate 100 Hz ticks."""

    def __init__(self):
        self.frames = deque(maxlen=256)
        self.frame_id = self.expired_id = None
        self.expirations = 0
        self.fresh_count = 0

    def observe(self, frame_id, now, usable, stale):
        if frame_id and frame_id != self.frame_id:
            self.frame_id = frame_id
            if len(self.frames) == self.frames.maxlen:
                self.fresh_count -= self.frames.popleft()[1]
            self.frames.append((now, int(usable)))
            self.fresh_count += int(usable)
        if stale and frame_id and self.expired_id != frame_id:
            self.expired_id = frame_id
            self.expirations += 1
        while self.frames and self.frames[0][0] <= now - 2.:
            self.fresh_count -= self.frames.popleft()[1]
        if len(self.frames) < 2:
            return 0., 0.
        period = max(.001, now - self.frames[0][0])
        return (len(self.frames)-1) / period, (self.fresh_count-self.frames[0][1]) / period


_JOG_STATUS = {1: 'W · 手动前进', -1: 'S · 手动后退', 5: '↑ · 手动上升', -5: '↓ · 手动下降'}


def _y_clearance(context, settings, command, sample):
    # Signed distances in the base frame. Neither is the available W/S stroke.
    actual = sample['tcp_pose'][0][1]
    if np.array_equal(command, sample['actual']):
        target = actual
    else:
        target = context.compute_tcp_fk_and_jacobian(context.robot, command)[0][1]
    lower = settings.workspace_min[1]
    return dict(y_actual_mm=1000.*actual, y_command_mm=1000.*target, y_min_mm=1000.*lower,
                y_remaining_mm=1000.*(min(actual, target) - lower))


def _publish(context, settings, screen, sample, row):
    publisher = context.live_publisher
    due = publisher is not None and publisher.due(row['host_time'])
    if context.diag_recorder is None and not due:
        return
    row.update(roll_seq=screen.roll.completed, roll_done_at=screen.roll.completed_at,
               display_turn=screen.roll.display_turn)
    if screen.roll.mode:
        row['depth_source'] = screen.roll.message
    elif screen.limit_reason:
        row['depth_source'] = f'{screen.limit_reason}，转向已停止'
    elif screen.jog and not row.get('depth_source'):
        row['depth_source'] = (f'{screen.translation.limit_reason}，已停止'
                               if screen.translation.limit_reason else
                               _JOG_STATUS.get(screen.jog, ''))
    command = context.robot.get_command_pos()
    row.update({f'q_cmd_{i}': v for i, v in enumerate(command, 1)})
    if sample is not None:
        row.update(_y_clearance(context, settings, command, sample))
        geometry = getattr(context, 'screen_geometry', None)
        if geometry is not None:
            gap, name = geometry.clearance(sample['tcp_pose'])
            row.update(table_gap_mm=1000.*gap, lowest_part=name)
        row['y_per_100mm'] = 100. * screen.translation.forward_axis(context)[1]
        row.update(fb_time=sample['time'], fb_age_ms=(time.monotonic()-sample['time'])*1000.,
                   fb_read_ms=sample['read_ms'], fb_rate_hz=sample.get('rate_hz', context.feedback_hz),
                   fb_source=sample.get('source', ''))
        for prefix, name in [('q_act', 'actual'), ('q_fb_cmd', 'command')]:
            row.update({f'{prefix}_{i}': v for i, v in enumerate(sample[name], 1)})
        for name in ('mos_c', 'torque_nm', 'velocity'):
            if name in sample:
                row.update({f'{name}_{i}': v for i, v in enumerate(sample[name], 1)})
    if context.diag_recorder is not None:
        context.diag_recorder.log(row)
    if due:
        publisher.offer(row)


def run_screen_servo(context, settings):
    screen = ScreenFollow(context.screen_trigger_deg)
    feedback = ScreenFeedback()
    stats = ScreenFrameStats()
    last_face = None
    missing_since = None
    assist = None
    deadline = time.monotonic()
    previous = None
    skipped = 0
    while not context.stop_ctrl.is_set() and apply_servo_commands(context):
        started = time.monotonic()
        deadline += settings.ctrl_rate
        elapsed = settings.ctrl_rate if previous is None else started - previous
        dt = max(.001, min(.060, elapsed))
        previous = started
        with context.lock:
            following = context.control.following
            obs = context.observation
            frame_fields = obs.frame_fields
            point = None if obs.position_cam is None else np.array(obs.position_cam, dtype=float)
            visible = obs.visible
            frozen = obs.frozen or obs.bridged
            stamp, sequence = obs.observed_at, obs.sequence
            missed_at = obs.face_missed_at

        sample, reason = feedback.read(context, following)
        roll = camera_roll_rad(sample['tcp_pose'][1], context.t_tcp_camera) if sample else None
        if following and not reason and point is not None and (
                point.shape != (3,) or not np.isfinite(point).all() or point[2] <= 0):
            reason = '人脸目标无效，已暂停'
        if reason:
            following = False
        now = time.monotonic()
        age = now - stamp
        stale = visible and not (stamp > 0 and 0 <= age <= settings.target_stale_s)
        awaiting_frame = stale and not frozen and stamp > 0 and age > settings.target_stale_s
        visible = visible and not stale
        enabled = following and sample is not None
        usable = visible and not frozen and point is not None
        ready = enabled and usable
        if ready or not enabled:
            missing_since = None
        elif missing_since is None:
            missing_since = now
        face = frame_fields.get('face_id')
        if face:
            if last_face and face != last_face:
                screen.reset_turn()
            last_face = face
        fps, fresh_fps = stats.observe(frame_fields.get('frame_id'), now, usable, stale)
        # Only an explicit zero-face observation may bridge a missing detection.
        missed = (enabled and not visible and not stale and missed_at is not None
                  and 0 <= now - missed_at <= settings.target_stale_s)
        jog = context.screen_jog.read(now, enabled) if context.screen_jog else 0
        try:
            aim = point if ready else None
            if ready and getattr(context, 'aim_at_screen', False):
                if not all(key in frame_fields for key in ('aim_x','aim_y','aim_z')):
                    raise RuntimeError('屏幕中心补偿数据缺失，跟随已暂停')
                aim = (frame_fields['aim_x'], frame_fields['aim_y'], frame_fields['aim_z'])
                if not all(map(math.isfinite, aim)) or aim[2] <= 0.:
                    raise RuntimeError('屏幕中心补偿数据无效，跟随已暂停')
            if jog in DISTANCE_TARGETS_CM:
                if assist is None:
                    screen.reset()
                    assist = DistanceAssist()
                jog = assist.sample(jog, face, frame_fields.get('face_lock'), point if ready else None,
                                    stamp, now, sample['tcp_pose'] if sample else None,
                                    screen.translation.forward_axis(context), aim=aim)
            else:
                if assist is not None:
                    screen.reset()  # Never inherit a distance ramp when a manual key arrives.
                assist = None
            speed = screen.tick(context, settings, aim,
                                stamp if ready else now, dt, sample,
                                immediate_hold=not enabled, face_enabled=not assist and (ready or missed), jog=jog,
                                awaiting_frame=awaiting_frame and not assist, assist=assist,
                                fresh_for=settings.target_stale_s-age if ready else None)
            if assist and screen.translation.limit_reason:
                assist.stop(screen.translation.limit_reason + '，已停止调距')
        except RuntimeError as exc:
            screen.reset()
            context.robot.hold()
            speed, following, reason = 0., False, str(exc)
        if reason:
            print(f'[屏幕] 已暂停，{reason}', flush=True)
        waiting = following and sample is None
        mode = _motion_mode(screen, following, waiting, speed)
        if enabled and assist and not reason:
            mode = assist.mode
        elif enabled and not jog and awaiting_frame:
            mode = 'waiting_frame'
        elif mode == 'hold' and missing_since is not None and now-missing_since >= 2.:
            mode = 'standby'
        age_ms = age * 1000. if stamp > 0 and math.isfinite(age) else 0.
        with context.lock:
            status = context.control_status
            if reason:
                context.control.following = context.control.gesture_start_allowed = False
                status['error'] = reason
            elif following:
                status['error'] = '等待关节反馈，已保持' if waiting else ''
            status.update(active=bool(speed), joint_speed=speed, motion_mode=mode,
                          ctrl_dt_ms=elapsed * 1000., target_age_ms=age_ms,
                          target_seq=sequence, hold_latched=not speed, camera_roll_rad=roll)
            error = status.get('error', '')
        finished = time.monotonic()
        row = dict(frame_fields, host_time=started, following=int(following), visible=int(visible),
                   error=error, motion_mode=mode, joint_speed=speed, hold_latch=int(not speed),
                   seq=sequence, obs_stale=int(stale), obs_age_ms=age_ms, dt_s=elapsed,
                   detection_fps=fps, fresh_fps=fresh_fps, frame_expirations=stats.expirations,
                   target_stale_ms=1000.*settings.target_stale_s,
                   prev_skipped_ticks=skipped, ctrl_work_ms=(finished-started)*1000., overrun=int(finished > deadline),
                   camera_roll_deg='' if roll is None else math.degrees(roll),
                   fb_valid=int(sample is not None), q_cmd_valid=1)
        if ready:
            row.update(zip(('target_x', 'target_y', 'target_z'), point))
            row['face_distance_m'] = float(np.linalg.norm(point))
        if enabled and assist and not reason:
            row['depth_source'] = assist.message
        _publish(context, settings, screen, sample, row)
        # Skip missed periods. Never replay a burst of old actuator requests.
        now = time.monotonic()
        skipped = 1 + int((now - deadline) / settings.ctrl_rate) if now > deadline else 0
        deadline += skipped * settings.ctrl_rate
        context.stop_ctrl.wait(deadline - now)
