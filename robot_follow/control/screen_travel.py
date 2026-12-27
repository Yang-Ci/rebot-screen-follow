"""Offline travel estimates. This module cannot access the motor bus."""
from __future__ import annotations

import math
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from robot_follow.configuration.joint_limits import motor_limits
from robot_follow.control.boundary_home import check_return_position
from robot_follow.control.screen_follow import ScreenFollow
from robot_follow.hardware.kinematics import tcp_pose_and_jacobian
from robot_follow.hardware.screen_model import screen_model


class KinematicArm:
    """Ideal joint feedback for the exact same servo implementation as on the arm."""

    def __init__(self, urdf, calibration, tool_offset, dt=.03):
        if not calibration.get('j6_travel') or not calibration.get('zero_changed_at'):
            raise ValueError('需要本机零点及已核实的 J6 行程')
        self.offset = np.asarray(calibration['joint_offset_rad'], dtype=float)
        if self.offset.shape != (6,) or not np.isfinite(self.offset).all():
            raise ValueError('本机关节零位无效')
        self.model = screen_model(urdf)
        self.data = self.model.createData()
        self.joint_names = list(self.model.names)[1:]
        lower, upper = motor_limits(self.model.lowerPositionLimit, self.model.upperPositionLimit, calibration)
        self.q_min, self.q_max = np.array(lower), np.array(upper)
        self.tool_offset = np.asarray(tool_offset)
        self.dt = dt
        self.q = np.zeros(6)

    @classmethod
    def from_local(cls, urdf, tool_offset):
        path = Path(__file__).resolve().parents[2]/'config/joint_offset.json'
        if not path.is_file():
            raise ValueError('缺少本机零点，请核对 config/joint_offset.json')
        return cls(urdf, json.loads(path.read_text(encoding='utf-8')), tool_offset)

    def _build_q_full(self, q):
        return q + self.offset

    def fk(self, q):
        return tcp_pose_and_jacobian(self, q, self.tool_offset)

    def get_command_pos(self):
        return self.q.copy()

    def joint_vel_cmd(self, dq):
        self.q += self.dt*dq

    def set_screen_j6(self, angle):
        self.q[5] = angle

    def hold(self):
        pass


def validate_path(arm, geometry, home, settings):
    """Sample the synchronized joint path, keeping the separate TCP floor at HOME.

    The parked zero can be below the following-mode TCP floor. The physical
    assembly clearance is checked for the entire path, including zero.
    """
    home = np.asarray(home, dtype=float)
    start = np.zeros(6)
    if home.shape != (6,) or not np.isfinite(home).all():
        raise ValueError('HOME 姿态无效')
    # Parking may be outside the J2/J3 following margin. The target must
    # always respect every limit, and geometry checks include both endpoints.
    outside = np.flatnonzero((home < arm.q_min) | (home > arm.q_max))
    if outside.size:
        raise ValueError(f'HOME 姿态 J{outside[0]+1} 超出软限位')
    check_return_position(arm.fk(home)[0], settings.workspace_min, settings.workspace_max,
                          settings.workspace_radius, 'HOME')
    return geometry.check_sweep(arm.fk, start, home)


def _travel(ctx, settings, direction):
    arm = ctx.robot
    arm.q = ctx.home_joint_pos.copy()
    screen = ScreenFollow(8.)
    origin = arm.fk(arm.q)[0]
    axis = (np.array([0., 0., 1.]) if abs(direction) == 5 else screen.translation.forward_axis(ctx))
    axis = axis * math.copysign(1., direction)
    max_time = 3. + 1. / (.04 if abs(direction) == 5 else ctx.jog_speed_m_s)
    last_progress = last_mm = distance = 0.
    reason = '达到模拟时长'
    for i in range(math.ceil(max_time/arm.dt)):
        now = i*arm.dt
        feedback = dict(actual=arm.q.copy(), tcp_pose=arm.fk(arm.q))
        distance = float((feedback['tcp_pose'][0]-origin) @ axis) * 1000.
        if distance > last_mm+.1:
            last_progress, last_mm = now, distance
        elif now-last_progress > .6:
            reason = '接近运动边界'
            break
        screen.tick(ctx, settings, None, now, arm.dt, feedback, face_enabled=False, jog=direction)
        if screen.translation.limit_reason:
            reason = screen.translation.limit_reason
            break
        if np.any(arm.q > arm.q_max) or np.any(arm.q < arm.q_min):
            raise ValueError('行程模拟触及关节限位')
    return {'mm': max(0, math.floor(distance)), 'reason': reason}


def estimate_travel(arm, geometry, home, settings, camera_axes, speed, max_vel_cart):
    home = np.asarray(home, dtype=float)
    path_gap, part = validate_path(arm, geometry, home, settings)
    arm.q = home.copy()
    transform = np.eye(4)
    transform[:3, :3] = camera_axes
    ctx = SimpleNamespace(robot=arm, t_tcp_camera=transform, home_joint_pos=home,
                          screen_geometry=geometry, max_vel_cart=max_vel_cart, jog_speed_m_s=speed/100.,
                          compute_tcp_fk_and_jacobian=lambda robot, q: robot.fk(q))
    pose = arm.fk(home)
    screen = ScreenFollow(8.)
    screen.tick(ctx, settings, None, 0., .01, dict(actual=home, tcp_pose=pose), face_enabled=False, jog=2)
    roll = screen.roll
    rotation = {'available': roll.mode == 'rolling', 'reason': roll.message}
    if rotation['available']:
        gap, lowest = geometry.roll_clearance(pose, roll.target-home[5])
        rotation.update(degrees=round(math.degrees(roll.target-home[5])), gap_mm=math.floor(gap*1000),
                        lowest=lowest, reason='')
    return {
        'measured': geometry.measured, 'margin_mm': geometry.margin*1000,
        'path_gap_mm': math.floor(1000*path_gap), 'path_part': part,
        'y_per_100mm': round(100*screen.translation.forward_axis(ctx)[1], 1),
        'roll': rotation, 'speed_cm_s': speed,
        'directions': {name: _travel(ctx, settings, code)
                       for name, code in [('forward', 1), ('back', -1), ('up', 5), ('down', -5)]},
    }
