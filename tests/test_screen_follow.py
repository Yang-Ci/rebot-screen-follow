import importlib
import math
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np

from robot_follow.control.screen_follow import ScreenFollow
from robot_follow.perception.depth_sampling import get_median_depth
from robot_follow.perception.face import FacePipeline, face_status, preview_target
from robot_follow.runtime.cli import parse_args


class ScreenTests(unittest.TestCase):
    def test_roll_adapter_preserves_five_axes_and_rejects_jumps(self):
        with patch.dict(sys.modules, {'pinocchio': Mock()}):
            adapter = importlib.import_module('rebot_adapter').RebotAdapter
        robot = object.__new__(adapter)
        robot.io = NS(send_joint_positions_deg=Mock())
        robot.six_axis = True
        robot.q_min, robot.q_max = np.full(6, -1.), np.full(6, 1.)
        robot._q_target = np.array([.3, .43, .5, -.05, -.08, .99])
        original = robot._q_target.copy()
        robot.set_screen_j6(.995)
        np.testing.assert_allclose(robot.io.send_joint_positions_deg.call_args.args[0],
                                   np.degrees([*original[:5], .995]))
        for value in (1.001, .9, math.nan):
            with self.assertRaises(RuntimeError):
                robot.set_screen_j6(value)
        robot.six_axis = False
        with self.assertRaises(RuntimeError):
            robot.set_screen_j6(.996)
        robot.io.send_joint_positions_deg.assert_called_once()

    def test_face_projection_requires_in_frame_center_and_aligned_depth(self):
        detector = Mock()
        face = NS(location_data=NS(relative_bounding_box=NS(
            xmin=.6, ymin=.3, width=.2, height=.4)))
        pipeline = FacePipeline(lambda u, v, z: ((u-50)*z/100, (v-50)*z/100, z), detector)
        image = np.zeros((100, 100, 3), np.uint8)
        depth = np.full((100, 100), 800, np.uint16)
        outside = NS(location_data=NS(relative_bounding_box=NS(xmin=1., ymin=.3, width=.2, height=.4)))
        for invalid in (None, [outside]):
            detector.process.return_value.detections = invalid
            observation = pipeline.process(image, depth, .001)
            self.assertIsNone(observation.track)
            self.assertEqual(observation.face_missing, invalid is None)
        detector.process.return_value.detections = [face]
        result = pipeline.process(image, depth, .001)
        self.assertEqual(result.pixel, (70, 50))
        self.assertAlmostEqual(result.track['x3d'], .16)
        far = np.full_like(depth, 1700)
        pipeline.reset()  # independent scene, not a 90 cm jump between two frames
        self.assertAlmostEqual(pipeline.process(image, far, .001).track['z3d'], 1.7, places=5)
        self.assertEqual(get_median_depth(far, .001, 70, 50), 0)
        for invalid in (None, depth[:50], depth * 0, np.full_like(depth, 2100)):
            self.assertEqual(pipeline.process(image, invalid, .001).track['z3d'], 0)

    def test_nearest_face_with_valid_depth_and_stable_selection(self):
        detector = Mock()
        pipeline = FacePipeline(lambda u, v, z: ((u-50)*z/100, 0., z), detector)
        image = np.zeros((100, 100, 3), np.uint8)
        depth = np.zeros((100, 100), np.uint16)
        left, right = [NS(location_data=NS(relative_bounding_box=NS(
            xmin=x, ymin=.4, width=.2, height=.2))) for x in (.1, .7)]

        def observe(faces, a, b, now):
            detector.process.return_value.detections = faces
            depth[:, :50], depth[:, 50:] = a, b
            with patch('robot_follow.perception.face.time.monotonic', return_value=now):
                return pipeline.process(image, depth, .001)

        first = observe([left, right], 1350, 850, 1.)
        self.assertEqual(first.pixel, (80, 50))
        self.assertEqual(preview_target(first.track), (80, 50, 20, 20, True))
        self.assertEqual(first.track['others'], ((20, 50, 20, 20),))
        self.assertIn('2 张脸', face_status(first.track, False))
        self.assertEqual(observe([right, left], 820, 850, 1.03).pixel, (80, 50))
        self.assertEqual(observe([left, right], 710, 850, 1.06).pixel, (80, 50))
        self.assertEqual(observe([left, right], 710, 850, 1.10).pixel, (80, 50))
        self.assertEqual(observe([left, right], 710, 850, 1.16).pixel, (20, 50))
        # Do not turn towards someone behind the target during a brief miss.
        gap = observe([right], 0, 850, 1.19)
        self.assertIsNone(gap.track)
        self.assertFalse(gap.face_missing)
        self.assertEqual(observe([left, right], 700, 850, 1.22).pixel, (20, 50))
        self.assertEqual(observe([right], 0, 850, 1.40).pixel, (80, 50))
        pipeline.reset()
        self.assertEqual(observe([left, right], 0, 1400, 1.31).pixel, (80, 50))
        self.assertEqual(observe([left, right], 0, 2100, 1.35).track['z3d'], 0)

    def test_nearest_uses_camera_distance_not_just_depth(self):
        detector = Mock()
        detector.process.return_value.detections = [
            NS(location_data=NS(relative_bounding_box=NS(xmin=x, ymin=.4, width=.2, height=.2)))
            for x in (0., .4)]
        image = np.zeros((100, 100, 3), np.uint8)
        depth = np.full((100, 100), 1000, np.uint16)
        depth[:, :30] = 960
        pipeline = FacePipeline(lambda u, v, z: ((u-50)*z/100, 0., z), detector)
        self.assertEqual(pipeline.process(image, depth, .001).pixel, (50, 50))

    def test_near_fallback_only_on_missing_full_range_detection(self):
        full, near = Mock(), Mock()
        pipeline = FacePipeline(lambda u, v, z: (0., 0., z), full)
        pipeline.near_detector = near
        face = NS(location_data=NS(relative_bounding_box=NS(
            xmin=.4, ymin=.4, width=.2, height=.2)))
        near.process.return_value.detections = [face]
        image = np.zeros((80, 100, 3), np.uint8)
        full.process.return_value.detections = [face, face]
        self.assertEqual(pipeline.process(image, None, .001).track['z3d'], 0)
        full.process.return_value.detections = [face]
        self.assertEqual(pipeline.process(image, None, .001).pixel, (50, 40))
        near.process.assert_not_called()
        full.process.return_value.detections = []
        self.assertEqual(pipeline.process(image, None, .001).pixel, (50, 40))
        near.process.assert_called_once()
        pipeline.close()
        full.close.assert_called_once()
        near.close.assert_called_once()

    def test_deadband_distinct_frames_ramp_and_stop(self):
        controller = ScreenFollow(12)
        def step(deg, stamp):
            return controller.update([math.tan(math.radians(deg)), 0., 1.], stamp, .01, 1.).copy()
        for i in range(100):
            self.assertFalse(step(10, i*.01).any())
        for _ in range(100):
            self.assertFalse(step(15, 1.).any())
        last = np.zeros(3)
        for i in range(1, 250):
            deg = 16 if i < 100 else 8 if i < 150 else 1
            current = step(deg, 1+i*.01)
            self.assertLessEqual(np.linalg.norm(current-last), math.radians(.35)+1e-10)
            self.assertLessEqual(np.linalg.norm(current), math.radians(12)+1e-10)
            if i in (90, 149):
                self.assertGreater(current[1], 0)
            last = current
        self.assertFalse(last.any())
        for i in range(100):
            self.assertFalse(step(9, 4+i*.01).any())

    def test_brief_dips_do_not_require_a_motionless_face(self):
        controller = ScreenFollow(12)
        def sample(angle, i):
            return controller.update([math.tan(math.radians(angle)), 0, 1], i/30, 1/30, 1.)
        for i in range(30):
            self.assertFalse(sample(5 + math.sin(i), i).any())
        for i in range(30, 60):
            speed = sample(12.8 if i % 2 else 11.6, i)
        self.assertGreater(speed[1], 0.)
        controller.reset()
        for i in range(60):
            # Isolated peaks separated by long intervals must not accumulate.
            self.assertFalse(sample(12.4 if i % 15 < 3 else 11.5, i).any())

    def test_repeated_short_gaps_do_not_restart_confirmation(self):
        for interval in (7, 12):
            with self.subTest(interval=interval):
                screen = ScreenFollow(12)
                for i in range(65):
                    point = None if i % interval == interval-1 else [.35, 0., 1.]
                    speed = screen.update(point, i/30, 1/30, 1.)[1]
                    if i >= 8:
                        self.assertGreater(speed, 0.)
                        self.assertEqual(screen.started, 8/30)
                    if point is None:
                        self.assertEqual(speed, last)
                    last = speed

    def test_loss_cannot_start_a_move_or_reuse_an_expired_target(self):
        screen = ScreenFollow(12)
        for i in range(7):
            screen.update([.35, 0., 1.], i/30, 1/30, 1.)
        for i in range(7, 24):
            self.assertFalse(screen.update(None, i/30, 1/30, 1.).any())
        self.assertIsNone(screen.pending)
        self.assertFalse(screen.update([.35, 0., 1.], .8, 1/30, 1.).any())

    def test_ik_and_loss_hold_once(self):
        robot = Mock(q_min=np.full(6, -2.), q_max=np.full(6, 2.))
        robot.get_command_pos.return_value = np.zeros(6)
        context = NS(robot=robot, compute_tcp_fk_and_jacobian=Mock(
            return_value=(np.array([0., 0., .3]), np.eye(3), np.eye(6))), t_tcp_camera=np.eye(4))
        settings = NS(target_stale_s=.12, max_vel_angular=1., max_vel_joint=1., workspace_min=np.full(3, -1.),
                      workspace_max=np.ones(3), workspace_radius=1., damping_base=.01,
                      damping_adaptive=False)
        screen = ScreenFollow(12)
        def tick(point, i):
            return screen.tick(context, settings, point, 1+i*.03, .03, {'actual': np.zeros(6)})
        for i in range(20):
            tick([0., .3, 1.], i)
        dq = robot.joint_vel_cmd.call_args.args[0]
        self.assertLess(dq[3], 0.)
        np.testing.assert_array_equal(dq[[0, 1, 2, 4, 5]], 0)
        robot.reset_mock()
        # At 30 ms per tick a 150 ms gap is tolerated, then speed ramps to zero.
        initial = last = float(np.linalg.norm(dq))
        for i in range(20, 41):
            speed = tick(None, i)
            if i < 24:
                self.assertAlmostEqual(speed, initial)
            self.assertLessEqual(speed, last)
            self.assertLessEqual(last-speed, math.radians(35)*.03+1e-9)
            last = speed
        self.assertEqual(last, 0.)
        robot.hold.assert_called_once()
        self.assertEqual(tick([0., .3, 1.], 41), 0.)
        for i in range(42, 56):
            tick([0., .3, 1.], i)
        robot.reset_mock()
        self.assertEqual(screen.tick(context, settings, None, 2.68, .03, None,
                                     immediate_hold=True), 0.)
        robot.hold.assert_called_once()
        robot.joint_vel_cmd.assert_not_called()
        self.assertIsNone(screen.started)

    def test_six_axis_home_follow_hold_and_return(self):
        self.assertTrue(parse_args(['--screen-follow']).no_gripper)
        with patch.dict(sys.modules, {'motorbridge': NS(Controller=Mock, Mode=Mock), 'pinocchio': Mock()}):
            adapter = importlib.import_module('rebot_adapter')
            sdk = importlib.import_module('vendor.rebot_control.rebot')
            module = importlib.import_module('vendor.rebot_control.rebot.controller')
            with patch.dict(sys.modules, {'rebot': sdk}), \
                    patch.object(sdk.ReBotRSMITController, 'start'), \
                    patch.object(sdk.ReBotRSMITController, 'read_joint_angles') as read:
                io = adapter._ArmIO(six_axis=True)
                read.assert_not_called()
        arm = io.arm
        self.assertEqual([m.motor_id for m in arm.config.motors], list(range(1, 7)))
        robot = object.__new__(adapter.RebotAdapter)
        robot.io, robot.six_axis = io, True
        robot.q_min, robot.q_max = -np.ones(6), np.ones(6)
        robot.move_to_joints(np.zeros(6), wait=False, synchronized_home=True)
        robot.set_joint_speed_cap(15)
        robot.joint_vel_cmd(np.ones(6)*.1)
        self.assertEqual(len(arm.get_target_angles()), 6)
        robot.hold()
        with patch.object(arm, 'stop') as stop:
            robot.stop_from_position_hold()
            stop.assert_called_once_with(return_to_zero=True, wait=True,
                                         position_return_factory=unittest.mock.ANY)
            self.assertTrue(callable(stop.call_args.kwargs['position_return_factory']))
        arm.control_hz = 50.
        clock = [0.]
        def advance(delay):
            clock[0] += delay
        def snapshot(index):
            return NS(feedback_age_s=.001, feedback_sequence=round(clock[0]*50),
                      state=NS(can_id=index, status_code=2, arbitration_id=0, vel=0., pos=0., t_mos=30.))
        arm.motors = [NS(get_state_snapshot=lambda i=i: snapshot(i)) for i in range(1,7)]
        with patch.object(module, 'time', NS(monotonic=lambda: clock[0], perf_counter=lambda: clock[0],
                                             sleep=advance)), \
                patch.object(arm, '_read_positions_rad', return_value=[.1]*6), \
                patch.object(arm, '_send_mit_positions') as send:
            arm._safe_return_to_zero()
        self.assertTrue(all(len(call.args[0]) == 6 for call in send.call_args_list))
        np.testing.assert_array_equal(send.call_args.args[0], np.zeros(6))
