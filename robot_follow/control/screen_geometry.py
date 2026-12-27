"""Screen-centred sight line and additional table checks for the J6 assembly.

The conservative boxes cover the display, D435i and VESA bracket. They do
not model cables, the operator, arm links or obstacles elsewhere in the room.
"""
from itertools import product
import math

import numpy as np

from robot_follow.configuration.screen_geometry import validate_geometry
from robot_follow.control.table_safety import DOWNWARD_HORIZON_S


_SIGNS = np.array(list(product((-1., 1.), repeat=3)))
_NAMES = ('屏幕', '相机', '转接板')


def _rotation(rpy):
    x, y, z = np.radians(rpy)
    sx, sy, sz = np.sin((x, y, z))
    cx, cy, cz = np.cos((x, y, z))
    return np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array(
        [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])


class ScreenGeometry:
    def __init__(self, data, camera_axes, tool_offset=(0., 0., 0.)):
        data = validate_geometry(data)
        self.measured = data['measured']
        self.floor = data['table_height_mm'] / 1000.
        self.margin = data['clearance_mm'] / 1000.
        # Front view of the CAD: right, up, out. A forward-facing optical
        # frame reverses both lateral axes. Both rotate with J6 exactly once.
        flip = np.diag([-1., -1., 1.])
        drawing = np.asarray(camera_axes) @ flip
        if (not np.allclose(drawing.T @ drawing, np.eye(3)) or not np.isclose(np.linalg.det(drawing), 1.)
                or not np.allclose(drawing[:, 2], [0, 0, 1])):
            raise ValueError('屏幕轴向与 J6 模型不符')
        panel = np.array(data['panel_center_mm'])
        size = np.array(data['panel_size_mm'])
        camera = np.array(data['camera_body_center_mm'])
        self.alignment = _rotation(data['camera_rpy_deg'])
        body = flip @ self.alignment @ flip
        rgb = camera + body @ data['rgb_offset_mm']
        surface = panel + [0., 0., size[2]/2]
        self.shift = flip @ (rgb - surface) / 1000.
        corners = np.vstack((
            panel + _SIGNS*size/2,
            camera + (_SIGNS * [45., 12.5, 12.525]) @ body.T,
            # Outward-rounded AABB of the repository's 5 mm adapter STL.
            np.array([0., 48.5, 2.5]) + _SIGNS*[45., 93.5, 2.5],
        ))
        # The plane of the flange is 9 mm ahead of the joint origin.
        self.points = (corners @ drawing.T + [0., 0., 9.]) / 1000. - tool_offset
        self.tool_offset = np.asarray(tool_offset, dtype=float)
        if self.points.shape != (24, 3) or not np.isfinite(self.points).all():
            raise ValueError('无效的末端几何')

    def aim(self, point):
        """Return a fresh metric target relative to the centre of the glass."""
        aligned = self.alignment @ point + self.shift
        if not np.isfinite(aligned).all() or aligned[2] <= 0.:
            raise ValueError('屏幕中心视线无效')
        return aligned

    def heights(self, pose):
        tcp, rotation, _ = pose
        return tcp[2] - self.floor + self.points @ rotation[2]

    def clearance(self, pose):
        heights = self.heights(pose)
        index = np.argmin(heights)
        return float(heights[index]), _NAMES[index//8]

    def check_sweep(self, fk, start, end):
        """Sample a synchronized HOME move at 0.5° or less per joint.

        This estimates assembly clearance only. It does not authorize a move,
        claim a continuous collision proof or change any joint/TCP limits.
        """
        start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
        if any(q.shape != (6,) or not np.isfinite(q).all() for q in (start, end)):
            raise ValueError('前往 HOME 的路径角度无效')
        angle = float(np.max(abs(end-start)))
        if angle > math.tau:
            raise ValueError('前往 HOME 的单轴跨度过大')
        steps = max(1, math.ceil(angle/math.radians(.5)))
        minimum = (math.inf, '')
        for q in np.linspace(start, end, steps+1):
            gap, part = self.clearance(fk(q))
            if not math.isfinite(gap):
                raise ValueError('前往 HOME 的路径净空无效')
            minimum = min(minimum, (gap, part))
        gap, part = minimum
        if gap <= self.margin:
            raise ValueError(f'前往 HOME 的路径上{part}净空约 {gap*1000:.0f} mm，'
                             f'需大于 {self.margin*1000:.0f} mm')
        return minimum

    def guard(self, poses, dq):
        """Limit downward velocities at each corner, including angular sweep."""
        scale = 1.
        for pose in poses:
            tcp, rotation, jacobian = pose
            rel = self.points @ rotation.T
            gaps = rel[:, 2] + (tcp[2] - self.floor - self.margin)
            twist = jacobian @ dq
            dz = twist[2] + twist[3]*rel[:, 1] - twist[4]*rel[:, 0]
            if not np.isfinite(gaps).all() or not np.isfinite(dz).all():
                raise RuntimeError('屏幕桌面净空计算无效')
            if min(gaps) <= 0.:
                return 0., _NAMES[np.argmin(gaps)//8] + '桌面净空不足'
            down = dz < -1e-8
            if np.any(down):
                ratios = gaps[down] / (-dz[down] * DOWNWARD_HORIZON_S)
                scale = min(scale, float(np.min(ratios)))
                if scale < .05:
                    index = np.flatnonzero(down)[np.argmin(ratios)]
                    return 0., _NAMES[index//8] + '接近桌面'
        return scale, ''

    def roll_clearance(self, pose, delta):
        """Exact minimum z along a pure J6 arc, including interior extrema."""
        tcp, rotation, jacobian = pose
        axis = rotation.T @ jacobian[3:, 5]
        if (not math.isfinite(delta) or not np.allclose(np.abs(axis), [0., 0., 1.], atol=1e-8)
                or not np.isfinite(rotation).all()):
            raise RuntimeError('无法校验 J6 旋转轴')
        angle = delta*axis[2]
        lo, hi = min(0., angle), max(0., angle)
        centre = tcp - rotation @ self.tool_offset
        x, y, z = (self.points + self.tool_offset).T
        rx, ry, rz = rotation[2]
        a, b = rx*x + ry*y, ry*x - rx*y
        c = centre[2] - self.floor + rz*z
        # z(t) = c + a cos t + b sin t. Test the endpoints and the minimum
        # of each corner's sinusoid when it lies inside the requested arc.
        trough = lo + np.mod(np.arctan2(-b, -a)-lo, math.tau)
        ends = np.minimum(a, a*math.cos(angle) + b*math.sin(angle))
        heights = c + np.where(trough <= hi, -np.hypot(a, b), ends)
        if not np.isfinite(heights).all():
            raise RuntimeError('J6 旋转净空计算无效')
        index = np.argmin(heights)
        return float(heights[index]), _NAMES[index//8]

    def check_roll(self, start_poses, target):
        height, name = min(self.roll_clearance(pose, target-start) for pose, start in start_poses)
        if height <= self.margin:
            return f'{name}旋转净空 {height*1000:.0f} mm，需大于 {self.margin*1000:.0f} mm，已停止'
        return ''
