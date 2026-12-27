#!/usr/bin/env python3
"""Offline six-axis kinematics replay. No SDK, CAN, calibration, camera or logs."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from robot_follow.configuration.follow import FollowConfiguration
from robot_follow.control.screen_follow import ScreenFollow
from robot_follow.control.servo import ServoSettings
from robot_follow.control.screen_geometry import ScreenGeometry
from robot_follow.control.screen_travel import KinematicArm
from robot_follow.runtime.screen_jog import DEFAULT_JOG_SPEED_CM_S


# Use the public simulator's nominal pose, never the operator's taught HOME.
HOME = np.array([-.431305, .357576, .377139, .057931, -.036682, -.001537])
DT = .01
FPS = 20
DURATION = 46
CHAPTERS = [(0, '轻微晃动', '蓝点在启动圈内，屏幕保持不动'),
            (2, '向左转向', '偏角持续超过 8° 后开始转向'),
            (6, '换向跟随', '蓝点移向另一侧，进入内圈后减速'),
            (11, '向前移动', '按住 W，沿 HOME 正前方移动'),
            (13, '向后移动', '按住 S，沿同一方向退回'),
            (16, '独立升降', '沿底座竖直方向移动，保持屏幕朝向'),
            (20, '切到竖屏', '单独旋转 J6，其他五轴保持'),
            (33, '恢复横屏', '再次按 1，返回转动前的角度')]


def simulator(tool_offset):
    # Public reference calibration. Never read local zero, HOME or geometry files.
    nominal = dict(joint_offset_rad=[0.]*6, zero_changed_at='example',
                   j6_travel=dict(zero_changed_at='example', min_deg=-100, max_deg=100))
    arm = KinematicArm(ROOT/'assets/robot/description/urdf/ReBot_Arm_RS.urdf',
                       nominal, tool_offset, dt=DT)
    arm.q = HOME.copy()
    return arm


def build():
    config = FollowConfiguration()
    config.apply_follow_cfg(yaml.safe_load((ROOT/'config/follow.yaml').read_text(encoding='utf-8')))
    settings = ServoSettings.from_configuration(config)

    arm = simulator(config.tool_offset)

    # As in web/screen-model.js, nominal display up is link6 +X.
    transform = np.eye(4)
    transform[:3, :3] = [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]
    data = json.loads((ROOT/'config/screen_geometry.json').read_text(encoding='utf-8'))
    geometry = ScreenGeometry(data, transform[:3, :3], config.tool_offset)
    ctx = SimpleNamespace(robot=arm, t_tcp_camera=transform, home_joint_pos=HOME,
                          max_vel_cart=config.max_vel_cart, jog_speed_m_s=DEFAULT_JOG_SPEED_CM_S/100.,
                          screen_geometry=geometry, compute_tcp_fk_and_jacobian=lambda robot,q: robot.fk(q))
    tcp0, rot0, _ = arm.fk(HOME)
    screen = ScreenFollow(8.)
    samples = []
    for index in range(round(DURATION/DT)+1):
        t = index * DT
        tcp, rot, j = arm.fk(arm.q)
        # A synthetic target direction expressed in the fixed HOME frame.
        yaw = 3*math.sin(5*t) if t < 2 else 19 if t < 6 else -15
        pitch = 0 if t < 2 else 4 if t < 6 else -3
        ray = rot0 @ [math.tan(math.radians(pitch)), math.tan(math.radians(yaw)), 1.]
        point = transform[:3, :3].T @ rot.T @ ray
        jog = (1 if 11 <= t < 12.8 else -1 if 13.4 <= t < 15.2 else
               5 if 16 <= t < 17.55 else -5 if 18 <= t < 19.55 else
               2 if 20 <= t < 32 or 33 <= t < 45 else 0)
        feedback = dict(actual=arm.q.copy(), tcp_pose=(tcp, rot, j))
        speed = screen.tick(ctx, settings, point if t < 11 else None, t, DT,
                            feedback, face_enabled=t < 11, jog=jog)
        if (screen.limit_reason or screen.translation.limit_reason or screen.roll.mode == 'roll_limit'
                or np.any(arm.q > arm.q_max) or np.any(arm.q < arm.q_min)):
            raise RuntimeError(f'Unexpected simulated limit at {t}: {screen.limit_reason} '
                               f'{screen.translation.limit_reason} {screen.roll.message}')
        if index % round(1/(DT*FPS)) == 0:
            mode = (screen.roll.mode or screen.translation.mode or
                    ('moving' if speed else 'confirm' if screen.pending is not None else 'hold'))
            xy = np.rad2deg(np.arctan2(point[:2], point[2]))
            if index == 1600:
                start_height = tcp[2]
            distance = (1000 * (tcp[2] - start_height) if 16 <= t < 20
                        else 1000 * (tcp - tcp0) @ rot0[:, 2])
            samples.append([*[round(float(x), 6) for x in arm.q], round(float(xy[0]), 2),
                            round(float(xy[1]), 2), round(float(distance), 1), mode])
    return dict(fps=FPS, chapters=CHAPTERS, samples=samples)


if __name__ == '__main__':
    result = build()
    path = ROOT / 'web/screen-replay.json'
    path.write_text(json.dumps(result, ensure_ascii=False, separators=(',', ':'))+'\n', encoding='utf-8')
    print(f'{len(result["samples"])} samples, {DURATION} s → {path}')
