"""Hold-to-adjust distance to a deliberately selected face, with no auto restart."""
import math

import numpy as np

from robot_follow.runtime.screen_jog import DISTANCE_TARGETS_CM


class DistanceAssist:
    """Emit a bounded W or S request. All motion still uses the jog IK and guards."""

    max_speed = .02
    max_travel = .10
    deadband = .025

    def __init__(self):
        self.target = self.subject = self.began = self.start = None
        self.stamp = self.distance = self.origin = self.command_origin = None
        self.direction = self.count = 0
        self.mode = self.message = ''

    def stop(self, reason):
        self.mode, self.message = 'distance_stop', reason
        return 0

    def sample(self, target_cm, face_id, lock, point, stamp, now, pose, forward, *, aim=None):
        if self.mode == 'distance_stop':
            return 0
        if (type(target_cm) is not int or target_cm not in DISTANCE_TARGETS_CM
                or type(face_id) is not int or face_id <= 0 or face_id != lock
                or point is None or pose is None
                or not 0. <= now-stamp <= .12):
            return self.stop('人脸锁定或新鲜深度丢失，已停止调距')
        if self.target is None:
            self.target, self.subject, self.began = target_cm, lock, now
        elif self.target != target_cm or self.subject != lock:
            return self.stop('目标已变化，请松开再按')
        if not 0. <= now-self.began < 6.:
            return self.stop('单次调距已满 6 秒')
        # The label is distance to the camera. Pointing can instead be relative
        # to the screen centre when the camera sits above the display.
        distance = math.hypot(*point)
        x, y, z = point if aim is None else aim
        if (not all(map(math.isfinite, (distance, x, y, z))) or point[2] <= 0. or z <= 0.
                or math.atan2(math.hypot(x, y), z) > math.radians(10)):
            return self.stop('请先将人脸对准当前跟随中心')
        tcp, rotation, _ = pose
        if not .90 <= float(rotation[:, 2] @ forward) <= 1.000001:
            return self.stop('当前朝向与 HOME 进退方向偏差过大')
        if self.stamp is not None and (stamp < self.stamp or stamp-self.stamp > .12
                                       or abs(distance-self.distance) > .08):
            return self.stop('深度跳变或帧间隔过长，已停止调距')
        if stamp != self.stamp:
            self.count += 1
            if self.start is None:
                self.start = stamp
            self.stamp, self.distance = stamp, distance
        error = distance - target_cm/100.
        if abs(error) <= self.deadband:
            return self.stop('已进入目标距离 ±2.5 cm')
        sign = 1 if error > 0. else -1
        if self.direction and self.direction != sign:
            return self.stop('已越过目标，松开后再调节')
        self.direction = sign
        if self.count < 3 or stamp-self.start < .25:
            self.mode, self.message = 'distance_wait', '正在确认锁定人脸的距离'
            return 0
        if self.origin is None:
            self.origin = tcp.copy()
        self.mode = 'distance_move'
        self.message = f'向{"前" if sign > 0 else "后"}调至 {target_cm} cm · 松开停止'
        return sign

    def within_travel(self, commanded, actual):
        """Check both paths. A lagging joint must not unlock more commanded travel."""
        if self.command_origin is None:
            self.command_origin = commanded.copy()
        if (self.mode != 'distance_move' or self.origin is None
                or not np.linalg.norm(commanded-self.command_origin) < self.max_travel-.002
                or not np.linalg.norm(actual-self.origin) < self.max_travel-.002):
            self.stop('单次调距已接近 10 cm，请松开再按')
            return False
        return True
