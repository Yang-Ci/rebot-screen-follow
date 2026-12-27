"""Read the same HOME bytes that were shown to the operator."""
import hashlib
import json
from pathlib import Path


def read_home_snapshot(path, expected=None):
    # A profile ID hashes the name. Saving new angles under that name keeps
    # the ID. Check the contents from the same read used to decode the pose.
    raw = Path(path).read_bytes()
    revision = hashlib.sha256(raw).hexdigest()
    if expected is not None and expected != revision:
        raise ValueError('HOME 已更新，请刷新页面并重新核对起点和路径')
    return json.loads(raw.decode('utf-8')), revision
