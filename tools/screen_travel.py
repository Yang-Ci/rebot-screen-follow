#!/usr/bin/env python3
"""Read-only HOME planner. Never import the motor adapter or camera SDK."""
import argparse
import contextlib
import json
import os
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from robot_follow.configuration.follow import FollowConfiguration
from robot_follow.configuration.screen_geometry import load_geometry
from robot_follow.configuration.validation import validate_follow_cfg
from robot_follow.control.screen_geometry import ScreenGeometry
from robot_follow.control.screen_travel import KinematicArm, estimate_travel
from robot_follow.control.servo import ServoSettings
from robot_follow.hardware.screen_model import screen_camera_rotation
from robot_follow.runtime.screen_jog import DEFAULT_JOG_SPEED_CM_S, validate_jog_speed_cm_s


def forecast(home, speed):
    speed = validate_jog_speed_cm_s(speed)
    config = FollowConfiguration()
    cfg = config.load_follow_cfg(ROOT/'config/follow.yaml')
    validate_follow_cfg(cfg)
    config.apply_follow_cfg(cfg)
    settings = ServoSettings.from_configuration(config)
    axes = screen_camera_rotation()
    geometry = ScreenGeometry(load_geometry(), axes, config.tool_offset)
    path = Path(os.environ.get('REBOT_URDF_PATH', ROOT/'assets/robot/description/urdf/ReBot_Arm_RS.urdf'))
    arm = KinematicArm.from_local(path.expanduser(), config.tool_offset)
    return estimate_travel(arm, geometry, home, settings, axes, speed, config.max_vel_cart)


def main():
    parser = argparse.ArgumentParser(description='用本机零点和已保存的 HOME 离线估算屏幕行程，不连接设备')
    parser.add_argument('--home-file', type=Path, help='HOME JSON 文件，未指定时通过标准输入读取网页请求')
    parser.add_argument('--speed', type=float, default=DEFAULT_JOG_SPEED_CM_S, help='W/S 速度，cm/s')
    args = parser.parse_args()
    try:
        if args.home_file:
            home = json.loads(args.home_file.read_text(encoding='utf-8'))['home_joint_pos']
            speed = args.speed
        else:
            request = json.load(sys.stdin)
            home = np.radians(request['degrees'])
            speed = request['speed']
        with contextlib.redirect_stdout(sys.stderr):
            result = forecast(home, speed)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    except (KeyError, OSError, TypeError, RuntimeError, ValueError, OverflowError) as exc:
        print('TRAVEL_ERROR=' + str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
