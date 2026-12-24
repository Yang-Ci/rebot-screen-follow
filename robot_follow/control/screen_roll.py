"""One relative quarter turn of J6. Never clip a requested turn to a limit."""
import math


class ScreenRoll:
    def __init__(self):
        self.mode = ''
        self.message = ''
        self.elapsed = 0.
        self.settled = 0.

    def _finish(self, robot, message, mode='roll_limit'):
        robot.hold()
        self.mode, self.message = mode, message
        return 0.

    def tick(self, robot, command, actual, dt, max_speed):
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
            # The caller has latched the current command on all six axes.
            # Require room for the full turn from both angles before moving.
            for delta in (math.pi/2, -math.pi/2):
                if all(lo <= q + delta <= hi for q in (command, actual)):
                    break
            else:
                return self._finish(robot, f'J6 当前 {math.degrees(actual):+.1f}°，'
                                    f'限位 {math.degrees(lo):g}° 至 {math.degrees(hi):g}°，'
                                    '无法完整旋转 90°，未执行')
            self.start, self.delta = command, delta
            self.target = command + delta
            self.duration = 1.875 * abs(delta) / min(max_speed, math.radians(15.))
            self.mode = 'rolling'
            self.message = f'J6 旋转至 {math.degrees(self.target):+.1f}° · 再按 1 中止'
            return 0.

        # Advance only on live servo ticks. Never catch up after a stalled loop.
        self.elapsed += min(dt, .03)
        u = min(1., self.elapsed / self.duration)
        progress = u**3 * (10. + u * (-15. + 6.*u))
        robot.set_screen_j6(self.start + self.delta * min(1., progress))
        if u == 1.:
            if abs(command-self.target) <= math.radians(.05) and abs(actual-self.target) <= math.radians(1.):
                self.settled += min(dt, .03)
                if self.settled >= .15:
                    return self._finish(robot, 'J6 已完成 90° 旋转', 'roll_done')
            else:
                self.settled = 0.
            if self.elapsed > self.duration + 1.:
                raise RuntimeError('J6 旋转到位超时，跟随已暂停')
        return abs(self.delta) * 30. * u**2 * (1.-u)**2 / self.duration
