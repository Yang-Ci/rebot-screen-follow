"""Screen installation in the VESA drawing's millimetre frame (standard library)."""
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
BOUNDS = {
    'panel_size_mm': ((80, 50, 1), (900, 700, 100)),
    'panel_center_mm': ((-200, -200, 5), (200, 200, 160)),
    'camera_body_center_mm': ((-200, 50, 10), (200, 500, 180)),
    'rgb_offset_mm': ((-45, -13, -13), (45, 13, 13)),
    'camera_rpy_deg': ((-30,)*3, (30,)*3),
}


def _between(value, low, high):
    return type(value) in (float, int) and low <= value <= high and math.isfinite(value)


def validate_geometry(data):
    keys = set(BOUNDS) | {'table_height_mm', 'clearance_mm', 'measured'}
    if not isinstance(data, dict) or set(data) != keys or type(data['measured']) is not bool:
        raise ValueError('屏幕几何配置字段无效，请参照 config/screen_geometry.json')
    for name, (low, high) in BOUNDS.items():
        values = data[name]
        if not isinstance(values, list) or len(values) != 3 or not all(
                _between(v, a, b) for v, a, b in zip(values, low, high)):
            raise ValueError(f'屏幕几何参数 {name} 超出范围或不是三维向量')
    if not _between(data['table_height_mm'], 0., 500.) or not _between(data['clearance_mm'], 30., 300.):
        raise ValueError('桌面高度应为 0–500 mm，净空预留应为 30–300 mm')
    if data['panel_center_mm'][2] - data['panel_size_mm'][2]/2 < 0.:
        raise ValueError('屏幕背面不能穿过法兰')
    return data


def load_geometry(root=ROOT):
    directory = Path(root) / 'config'
    path = directory / 'screen_geometry.local.json'
    if not path.exists():
        path = directory / 'screen_geometry.json'
    return validate_geometry(json.loads(path.read_text(encoding='utf-8')))
