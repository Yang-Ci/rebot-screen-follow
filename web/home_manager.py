"""Manage local HOME profiles; validation runs in the robot Python environment."""
import hashlib
import json
import math
import re
import subprocess
import threading
from pathlib import Path

from host_runtime import arm_env, arm_python
from robot_follow.configuration.home_snapshot import read_home_snapshot


class HomeManager:
    def __init__(self, project):
        self.project = Path(project)
        self.directory = self.project / 'config/home_profiles'
        self._planning = threading.Lock()

    def travel(self, profile_id, speed, revision=None):
        """One offline simulation at a time. Never hold the controller lock."""
        profile = self.read(profile_id, revision)
        if not self._planning.acquire(timeout=2.):
            raise RuntimeError('上一次行程预估尚未结束，请稍后重试')
        try:
            env = arm_env()
            env.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
            proc = subprocess.run([str(arm_python(self.project)), str(self.project/'tools/screen_travel.py')],
                                  input=json.dumps(dict(degrees=profile['degrees'], speed=speed), allow_nan=False),
                                  env=env, encoding='utf-8', errors='replace',
                                  capture_output=True, timeout=8)
            if proc.returncode:
                detail = next((line.split('=', 1)[1] for line in proc.stderr.splitlines()
                               if line.startswith('TRAVEL_ERROR=')), '请检查 Pinocchio 和本机标定')
                raise RuntimeError(detail[:250])
            return json.loads(proc.stdout)
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            raise RuntimeError('行程预估不可用，请检查机械臂 Python 环境') from exc
        finally:
            self._planning.release()

    def read(self, profile_id, revision=None):
        if not isinstance(profile_id, str) or not re.fullmatch('[a-f0-9]{64}', profile_id):
            raise ValueError('HOME 选择无效')
        path = self.directory / (profile_id + '.json')
        if path.is_symlink():
            raise ValueError('HOME 文件无效')
        try:
            data, revision = read_home_snapshot(path, revision)
            name, pose = data['name'], data['home_joint_pos']
            if (not isinstance(name, str) or not name or len(name) > 40 or name.strip() != name
                    or hashlib.sha256(name.encode('utf-8')).hexdigest() != profile_id
                    or not isinstance(pose, list) or len(pose) != 6
                    or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in pose)):
                raise ValueError('HOME 文件内容无效')
            return {'id': profile_id, 'name': name, 'revision': revision,
                    'degrees': [math.degrees(x) for x in pose]}
        except (OSError, KeyError, TypeError, json.JSONDecodeError) as exc:
            raise ValueError('HOME 不存在或文件无效') from exc

    def list(self):
        entries = []
        for path in sorted(self.directory.glob('*.json')):
            try:
                entries.append(self.read(path.stem))
            except ValueError:
                continue
        return sorted(entries, key=lambda row: row['name'])

    def validate(self, name, degrees, *, save):
        try:
            proc = subprocess.run([str(arm_python(self.project)),
                                   str(self.project / 'tools/home_profile_cli.py')]
                                  + ([] if save else ['--check']),
                                  input=json.dumps({'name': name, 'degrees': degrees}, allow_nan=False),
                                  env=arm_env(), encoding='utf-8', errors='replace',
                                  capture_output=True, timeout=10)
        except (OSError, subprocess.SubprocessError, TypeError, ValueError) as exc:
            raise ValueError('无法验证 HOME，请检查机械臂环境和输入') from exc
        if proc.returncode:
            detail = next((line[11:] for line in proc.stderr.splitlines()
                           if line.startswith('HOME_ERROR=')), '无法验证 HOME')
            raise ValueError(detail[:250])
        line = next((line[10:] for line in proc.stdout.splitlines() if line.startswith('HOME_JSON=')), None)
        if line is None:
            raise ValueError('HOME 验证没有返回结果')
        try:
            return json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError('HOME 验证结果无效') from exc

    def checked_path(self, profile_id, revision=None):
        profile = self.read(profile_id, revision)
        self.validate(profile['name'], profile['degrees'], save=False)
        return self.directory / (profile_id + '.json')
