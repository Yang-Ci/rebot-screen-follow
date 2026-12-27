"""Alternate between a J6 quarter turn and the stored pre-turn command."""
import math
import time


class ScreenRoll:
    def __init__(self):
        self.origin = None
        self.completed = self.display_turn = 0
        self.completed_at = 0.
        self.reset_motion()

    def reset_motion(self):
        # A key release or pause ends the motion, not the screen session.
        self.returning = False
        self.mode = ''
        self.message = ''
        self.elapsed = 0.
        self.settled = 0.

    def _finish(self, robot, message, mode='roll_limit'):
        robot.hold()
        self.mode, self.message = mode, message
        return 0.

    def tick(self, robot, command, actual, dt, max_speed, *, check_path=None):
        if self.mode in ('roll_limit', 'roll_done'):
            return 0.
        lo, hi = robot.q_min[5], robot.q_max[5]
        if (not all(math.isfinite(x) for x in (lo, hi, command, actual, dt, max_speed))
                or dt <= 0 or max_speed <= 0 or not lo <= actual <= hi
                or not lo <= command <= hi):
            raise RuntimeError('J6 角度、限位或速度异常，旋转已停止')
        if abs(command - actual) > math.radians(3.):
            raise RuntimeError('J6 实测与指令相差超过 3°，旋转已停止')
        if not self.mode:
            self.returning = self.origin is not None
            if self.returning:
                # Face following may have moved J6 since the outward turn.
                # Restore the absolute command, without accumulating offsets.
                if not lo <= self.origin <= hi:
                    return self._finish(robot, 'J6 旋转前角度已超出限位，未执行返回')
                self.target = self.origin
            else:
                for delta in (math.pi/2, -math.pi/2):
                    if all(lo <= q + delta <= hi for q in (command, actual)):
                        self.target = command + delta
                        break
                else:
                    return self._finish(robot, f'J6 当前 {math.degrees(actual):+.1f}°，'
                                        f'限位 {math.degrees(lo):g}° 至 {math.degrees(hi):g}°，'
                                        '无法完整旋转 90°，未执行')
            if check_path and (reason := check_path(self.target)):
                return self._finish(robot, reason)
            self.start, self.delta = command, self.target - command
            self.duration = max(.5, 1.875 * abs(self.delta) / min(max_speed, math.radians(15.)))
            self.mode = 'rolling'
            action = '返回' if self.returning else '旋转至'
            self.message = f'J6 {action} {math.degrees(self.target):+.1f}° · 再按 1 中止'
            return 0.

        if check_path and (reason := check_path(self.target)):
            return self._finish(robot, reason)
        # Advance only on live servo ticks. Never catch up after a stalled loop.
        self.elapsed += min(dt, .03)
        u = min(1., self.elapsed / self.duration)
        progress = u**3 * (10. + u * (-15. + 6.*u))
        robot.set_screen_j6(self.target if u == 1. else self.start + self.delta * min(1., progress))
        if self.origin is None:
            self.origin = self.start
        if u == 1.:
            if abs(command-self.target) <= math.radians(.05) and abs(actual-self.target) <= math.radians(1.):
                self.settled += min(dt, .03)
                if self.settled >= .15:
                    if self.returning:
                        self.origin = None
                        message = f'J6 已返回旋转前的 {math.degrees(self.target):+.1f}°'
                    else:
                        message = f'J6 已转 90° · 再按 1 返回 {math.degrees(self.origin):+.1f}°'
                    self._finish(robot, message, 'roll_done')
                    # Only a settled move produces a desktop event. Releases,
                    # cancellations and partial turns do not change it.
                    self.completed += 1
                    self.completed_at = time.monotonic()
                    self.display_turn = 0 if self.returning else (1 if self.delta > 0. else -1)
                    return 0.
            else:
                self.settled = 0.
            if self.elapsed > self.duration + 1.:
                raise RuntimeError('J6 旋转到位超时，跟随已暂停')
        return abs(self.delta) * 30. * u**2 * (1.-u)**2 / self.duration
