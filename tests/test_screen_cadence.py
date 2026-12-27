"""Deterministic slow-frame and stream loss tests, no clocks or devices."""
import math
from queue import SimpleQueue
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.control.screen_follow import ScreenFollow
from robot_follow.control.screen_servo import run_screen_servo, ScreenFrameStats
from robot_follow.runtime.control import RunControl
from robot_follow.runtime.observation import TargetObservation


class FrameCadenceTests(unittest.TestCase):
    def simulate(self, fps, *, delay=.015, duration=2., until=1.45, assist=False,
                 center=False, lose_at=None, manual_at=None):
        clock = [10.]
        obs, rows = TargetObservation(), []
        robot = Mock(q_min=np.full(6, -2.), q_max=np.full(6, 2.))
        robot.is_stopping.return_value = False
        robot.get_command_pos.return_value = np.zeros(6)
        stop = threading.Event()
        sample = dict(actual=np.zeros(6), command=np.zeros(6), source='cache', read_ms=.1)
        fb = NS(snapshot=lambda: dict(sample, time=clock[0]-.005))
        ctx = NS(robot=robot, t_tcp_camera=np.eye(4), screen_trigger_deg=8.,
                 home_joint_pos=np.zeros(6), stop_ctrl=stop, lock=threading.Lock(),
                 compute_tcp_fk_and_jacobian=lambda r, q: (np.array([0., 0., .4]), np.eye(3), np.eye(6)),
                 observation=obs, screen_jog=None, control_status={}, web_commands=SimpleQueue(),
                 max_vel_cart=.1, jog_speed_m_s=.08, aim_at_screen=center,
                 control=RunControl(following=True), feedback_sampler=fb, feedback_hz=100.,
                 live_publisher=None, diag_recorder=NS(log=rows.append))
        settings = NS(target_stale_s=.12, ctrl_rate=.01, max_vel_angular=1., max_vel_joint=1.,
                      workspace_min=np.full(3, -1.), workspace_max=np.ones(3), workspace_radius=1.,
                      damping_base=.01, damping_adaptive=False, max_accel=.25)
        if assist:
            ctx.screen_jog = NS(read=lambda now, enabled:
                                1 if manual_at and now-10. >= manual_at else 60)
        def advance(dt=0.):
            clock[0] += dt
            t = clock[0]-10.
            if t >= duration:
                stop.set()
            if t <= until and t+1e-9 >= obs.frame_id/fps:
                now = 10. + obs.frame_id/fps
                obs.frame_id += 1
                obs.frame_fields = {'frame_id': obs.frame_id, 'face_lock': 2, 'face_id': 2}
                if lose_at is not None and t >= lose_at:
                    obs.visible = False
                    obs.position_cam = None
                    obs.face_missed_at = now
                    obs.frame_fields['face_id'] = 0
                    return
                x, y, z = (0., .13, .65) if assist else (math.tan(math.radians(12.)), 0., 1.)
                if center:
                    obs.frame_fields.update(aim_x=0., aim_y=0., aim_z=z)
                obs.publish(dict(x3d=x, y3d=y, z3d=z, lost=0),
                            observed_at=now-delay, arrived_at=now, published_at=now, hardware_time=True)
        advance()
        with patch('robot_follow.control.screen_servo.time.monotonic', side_effect=lambda: clock[0]), \
                patch.object(stop, 'wait', side_effect=advance):
            run_screen_servo(ctx, settings)
        return rows

    def test_distinct_low_rate_frames_confirm_but_stale_never_drives(self):
        for fps in (5, 6, 10, 15, 30):
            with self.subTest(fps=fps):
                rows = self.simulate(fps)
                moving = [r for r in rows if r['joint_speed']]
                self.assertTrue(moving)
                self.assertGreaterEqual(moving[0]['frame_id'], 3)
                self.assertGreaterEqual(moving[0]['host_time'], 10.25 - 1e-6)
                self.assertTrue(all(0 <= r['obs_age_ms'] <= 120 for r in moving))
                self.assertFalse(rows[-1]['joint_speed'])
                self.assertEqual(rows[-1]['motion_mode'], 'waiting_frame')
                self.assertLessEqual(rows[-1]['frame_expirations'], rows[-1]['frame_id'])

    def test_single_repeated_or_late_frames_never_turn(self):
        for rows in (self.simulate(3), self.simulate(5, until=.205), self.simulate(30, delay=.14)):
            self.assertFalse(any(r['joint_speed'] for r in rows))

    def test_assistance_uses_corrected_aim_and_fresh_depth_without_late_restart(self):
        rows = self.simulate(30, center=True, assist=True, lose_at=.8)
        moves = [r for r in rows if r['joint_speed']]
        self.assertTrue(moves)
        self.assertTrue(all(r['motion_mode']=='distance_move' and 10.25 <= r['host_time'] < 10.84
                            and 0 < r['joint_speed'] <= .02 for r in moves))
        self.assertEqual(rows[-1]['motion_mode'], 'distance_stop')
        for kwargs in (dict(center=False), dict(center=True, delay=.13)):
            self.assertFalse(any(r['joint_speed'] for r in self.simulate(30, assist=True, **kwargs)))

    def test_command_transition_and_long_absence(self):
        rows = self.simulate(30, assist=True, center=True, manual_at=.8)
        self.assertGreater(max(r['joint_speed'] for r in rows if r['host_time']>11.2), .07)
        self.assertFalse(any(r['joint_speed'] for r in self.simulate(30, center=True)))
        rows = self.simulate(30, until=4., duration=3., lose_at=.75)
        self.assertEqual(rows[-1]['motion_mode'], 'standby')
        self.assertFalse(any(r['joint_speed'] for r in rows if r['host_time']>11.4))

    def test_explicit_miss_does_not_get_longer_grace(self):
        s = ScreenFollow(8.)
        for t in (0., .05, .10, .15, .2, .25):
            s.update((.4, 0., 1.), t, .01, 1.)
        self.assertIsNotNone(s.started)
        s.update(None, .3, .01, 1.)
        s.update((.4, 0., 1.), .45, .01, 1.)
        self.assertIsNone(s.started)

    def test_fps_drops_when_camera_stops_and_expiry_counts_once(self):
        stats = ScreenFrameStats()
        for i in range(50):
            fps, usable = stats.observe(i//10+1, i/100., True, False)
        self.assertAlmostEqual(stats.observe(6, .5, True, False)[1], 10.)
        for t in (.7, .8, 3.):
            rates = stats.observe(6, t, False, True)
        self.assertEqual(rates, (0., 0.))
        self.assertEqual(stats.expirations, 1)
