"""Platform details shared by the dashboard's isolated Python workers."""
import os
import subprocess
from pathlib import Path

WINDOWS = os.name == 'nt'


def arm_python(project):
    """Keep the venv path intact even when python is a symlink."""
    override = os.environ.get('REBOT_PYTHON')
    if override:
        return Path(override).expanduser().absolute()
    return Path(project).absolute() / '.venv-arm' / ('Scripts/python.exe' if WINDOWS else 'bin/python')


def arm_env():
    """UTF-8 pipes and logs on every host. Never inherit an old control session."""
    env = os.environ.copy()
    for key in ('REBOT_TELEMETRY_PORT', 'REBOT_TELEMETRY_TOKEN', 'REBOT_CONTROL_LOCK_FD',
                'REBOT_WINDOWS_CONTROL_PORT', 'REBOT_WINDOWS_CONTROL_TOKEN',
                'REBOT_WEB_READY_PATH', 'REBOT_WEB_PREVIEW_PATH', 'REBOT_GRAVITY_MODE'):
        env.pop(key, None)
    env.update(PYTHONUTF8='1', PYTHONIOENCODING='utf-8')
    return env


def session_options():
    if WINDOWS:
        return {'creationflags': subprocess.CREATE_NEW_PROCESS_GROUP}
    return {'start_new_session': True}


def face_model(project, filename):
    """Prefer local overrides, then bundled weights, then legacy venv assets."""
    for directory in ('config', 'assets/face-models'):
        model = Path(project) / directory / filename
        if model.is_file():
            return model
    folder = arm_python(project).parent
    prefix = folder.parent if folder.name.lower() in ('scripts', 'bin') else folder
    roots = [prefix / 'Lib/site-packages', *sorted((prefix / 'lib').glob('python*/site-packages'))]
    for root in roots:
        model = root / 'mediapipe/modules/face_detection' / filename
        if model.is_file():
            return model
    return None
