"""Portable CLI and explicit, offline model installation."""
from contextlib import redirect_stderr
import hashlib
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from robot_follow.runtime.cli import parse_args
from tools.install_models import BUNDLED, MODELS, Model, install
from web.host_runtime import face_model


class SetupTests(unittest.TestCase):
    def test_legacy_default_and_screen_serial(self):
        self.assertEqual(parse_args([]).camera, 'gemini2')
        screen = parse_args(['--screen-follow', '--camera-serial', '000123'])
        self.assertEqual(screen.camera, 'd435i')
        self.assertEqual(screen.camera_serial, '000123')
        self.assertTrue(screen.no_gripper)

    def test_screen_speed_finite_and_bounded(self):
        args = ['--screen-follow', '--jog-speed-cm-s']
        self.assertEqual(parse_args(['--screen-follow']).jog_speed_cm_s, 8)
        for speed in (1, 8, 9, 10):
            self.assertEqual(parse_args(args + [str(speed)]).jog_speed_cm_s, speed)
        with redirect_stderr(io.StringIO()):
            for invalid in ['nan', 'inf', '0', '-1', '10.01']:
                with self.assertRaises(SystemExit):
                    parse_args(args + [invalid])

    def test_optical_axis_default_and_screen_center_explicit_only_for_d435i(self):
        self.assertFalse(parse_args(['--screen-follow']).screen_center)
        self.assertTrue(parse_args(['--screen-follow', '--screen-center']).screen_center)
        with redirect_stderr(io.StringIO()):
            for args in (['--screen-center'],['--screen-follow','--screen-center','--camera','gemini336']):
                with self.assertRaises(SystemExit):
                    parse_args(args)

    def test_installer_rejects_lfs_and_preserves_user_files(self):
        with TemporaryDirectory() as root:
            model = Path(root) / MODELS['yunet'].name
            source = Path(root) / 'download'
            source.write_bytes(b'git-lfs pointer')
            with self.assertRaises(ValueError):
                install(MODELS['yunet'], Path(root), source)
            self.assertFalse(model.exists())
            model.write_bytes(b'user')
            with self.assertRaises(ValueError):
                install(MODELS['yunet'], Path(root), source)
            self.assertEqual(model.read_bytes(), b'user')

    def test_local_model_install_does_not_need_network(self):
        with TemporaryDirectory() as root:
            model = Path(root) / MODELS['yunet'].name
            source = Path(root) / 'download'
            data = b'offline test'
            source.write_bytes(data)
            spec = Model(model.name, hashlib.sha256(data).hexdigest(), len(data))
            install(spec, Path(root), source)
            install(spec, Path(root), source)
            self.assertEqual(model.read_bytes(), data)

    def test_installer_copies_verified_bundled_models_by_default(self):
        with TemporaryDirectory() as root:
            for spec in MODELS.values():
                with self.subTest(model=spec.name):
                    install(spec, Path(root))
                    installed = (Path(root) / spec.name).read_bytes()
                    self.assertEqual(len(installed), spec.size)
                    self.assertEqual(hashlib.sha256(installed).hexdigest(), spec.digest)

    def test_browser_uses_bundled_weights_unless_overridden(self):
        short = 'face_detection_short_range.tflite'
        self.assertEqual(hashlib.sha256((BUNDLED / short).read_bytes()).hexdigest(),
                         'bbff11cebd1eb27a1e004cae0b0e63ec8c551cbf34a4451148b4908b8db3eca8')
        with TemporaryDirectory() as root:
            project = Path(root)
            (project / 'assets/face-models').mkdir(parents=True)
            (project / 'config').mkdir()
            for name in (short, MODELS['browser'].name):
                bundled = project / 'assets/face-models' / name
                bundled.write_bytes((BUNDLED / name).read_bytes())
                self.assertEqual(face_model(project, name), bundled)
                override = project / 'config' / name
                override.write_bytes(b'local override')
                self.assertEqual(face_model(project, name), override)
