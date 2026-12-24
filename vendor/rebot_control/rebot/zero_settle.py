"""Six-axis zero verification using distinct, post-trajectory MIT replies."""
from __future__ import annotations

import math


class ZeroSettle:
    MAX_AGE = .040
    LOSS_TIMEOUT = .100

    def __init__(self, config, start):
        self.cfg = config
        self.start = self.last_valid = start
        self.sequence = None
        self.angles = self.speeds = None
        self.reason = '等待六轴新反馈'
        self.stable_since = None
        self.new_frame = False
        self.dt = 0.

    def _reset(self, reason):
        self.stable_since = None
        self.reason = reason
        return False

    def observe(self, samples, now):
        """Only a complete, newer frame can advance the dwell or the trim."""
        self.new_frame = False
        if len(samples) != 6:
            return self._reset('六轴反馈不完整')
        stamps, angles, velocities, sequence = [], [], [], []
        for j, sample in enumerate(samples, 1):
            if sample is None:
                return self._reset(f'J{j} 反馈缺失')
            age, state = sample.feedback_age_s, sample.state
            if not 0. <= age <= self.MAX_AGE or now - age < self.start:
                return self._reset(f'J{j} 反馈过期')
            if (state.can_id != j or state.status_code != 2
                    or (state.arbitration_id >> 16) & 0x3f or getattr(state, 'fault_code', 0)):
                raise RuntimeError(f'J{j} 反馈编号异常或驱动未正常运行')
            if not all(math.isfinite(x) for x in (state.pos, state.vel)):
                return self._reset(f'J{j} 位置或速度无效')
            stamps.append(now - age)
            angles.append(math.degrees(state.pos))
            velocities.append(math.degrees(state.vel))
            sequence.append(sample.feedback_sequence)

        stamp = min(stamps)
        if self.sequence is not None and any(a < b for a, b in zip(sequence, self.sequence)):
            raise RuntimeError('回零反馈序号回退')
        # A sample sweep may straddle two CAN cycles. Do not restart a good
        # window just because one reply has not arrived yet. Still validate
        # every observed angle, velocity and excursion, including mixed frames.
        complete = self.sequence is None or all(a > b for a, b in zip(sequence, self.sequence))
        gap = stamp - self.last_valid
        if gap > self.MAX_AGE:
            self.stable_since = None
        if complete and gap > 0.:
            self.dt = min(.01, gap)
            self.last_valid, self.sequence = stamp, sequence
            self.angles, self.speeds = angles, velocities
            self.new_frame = True
        worst = max(range(6), key=lambda i: abs(angles[i]))
        if abs(angles[worst]) > self.cfg.zero_tolerance_deg:
            return self._reset(f'J{worst+1} 偏差 {angles[worst]:+.2f}°')
        fastest = max(range(6), key=lambda i: abs(velocities[i]))
        if abs(velocities[fastest]) > self.cfg.zero_speed_deg_s:
            return self._reset(f'J{fastest+1} 速度 {velocities[fastest]:+.2f}°/s')
        if self.stable_since is None:
            if not self.new_frame:
                return False
            self.stable_since = max(stamps)
            self.low, self.high = angles.copy(), angles.copy()
        for i, q in enumerate(angles):
            self.low[i], self.high[i] = min(self.low[i], q), max(self.high[i], q)
            if self.high[i] - self.low[i] > self.cfg.zero_span_deg:
                return self._reset(f'J{i+1} 仍在移动')
        self.reason = '连续稳定时间不足'
        return self.new_frame and stamp - self.stable_since >= self.cfg.settle_time_s
