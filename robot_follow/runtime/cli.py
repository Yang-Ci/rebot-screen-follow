"""Command-line interface for the local robot runtime."""

import argparse
import math
import os
from pathlib import Path

from robot_follow.runtime.screen_jog import DEFAULT_JOG_SPEED_CM_S, validate_jog_speed_cm_s

HOME_SPEED_LIMIT_DEG_S = math.degrees(0.5)  # DigitalTwin safe_home max_vel in rad/s

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="六轴屏幕跟随或腕部相机手掌跟随")
    p.add_argument("--screen-follow", action="store_true",
                   help="六轴屏幕跟随（已拆 J7），最近的有效人脸持续偏离中心时转向")
    p.add_argument("--screen-center", action="store_true",
                   help="按已核对的屏幕中心和 RGB 光心偏移校正 D435i 人脸视线")
    p.add_argument("--jog-speed-cm-s", type=float, default=DEFAULT_JOG_SPEED_CM_S,
                   help="屏幕模式 W/S 手动进退速度上限（cm/s），默认 %(default)s")
    p.add_argument("--face-trigger-deg", type=float, default=12.,
                   help="屏幕跟随启动偏角，默认 12°，停止偏角为其四分之一")
    p.add_argument("--compliant-follow", action="store_true",
                   help="用移动笛卡尔弹簧点跟随手掌，保持启动朝向，参考速度最高 0.04 m/s")
    p.add_argument("--distance", type=float, default=None,
                   help="期望相机到掌心距离（米），建议 0.20~0.50；"
                        "不传则用 config/follow.yaml 的 follow.distance")
    p.add_argument("--gain", type=float, default=None,
                   help="竖直/深度方向位置增益（Y/Z）；"
                        "不传则用 follow.yaml 的 follow.gain")
    p.add_argument("--gain-x", type=float, default=None,
                   help="水平方向（左右跟随）位置增益，左右晃动就调低它；"
                        "不传则用 follow.yaml 的 follow.gain_x")
    p.add_argument("--max-vel", type=float, default=None,
                   help="最大末端线速度 m/s；不传则用 follow.yaml 的 follow.max_vel")
    p.add_argument("--camera", choices=["gemini2", "gemini305", "gemini336", "d435i"], default=None,
                   help="相机型号，屏幕默认 d435i，传统手掌模式默认 gemini2")
    p.add_argument("--camera-serial", help="指定相机序列号，多台 D435i 同时连接时使用")
    p.add_argument("--gemini2-urdf-pose", action="store_true",
                   help="兼容旧命令：Gemini 336 使用 URDF 名义相机位姿")
    p.add_argument("--home-j34-tolerance", type=float, default=2.0, metavar="DEG",
                   help="普通 HOME 的 J3/J4 实际到位容差，范围 2~4°")
    p.add_argument("--home-speed", type=float, default=HOME_SPEED_LIMIT_DEG_S, metavar="DEG_S",
                   help="普通 HOME 速度上限，默认 0.5 rad/s（约 28.65°/s），可调低")
    p.add_argument("--stationary-joint-hold", action=argparse.BooleanOptionalAction,
                   default=None, help="手掌静止时保持关节指令位置；不指定时使用相机配置")
    p.add_argument("--keep-gripper-position", action="store_true",
                   help="与 --no-gripper 一起使用：保持夹爪当前位置")
    p.add_argument("--ir-emitter", choices=["auto", "on", "off"], default="auto",
                   help="仅无彩色传感器的红外回退模式使用，auto 在纯视觉时关闭投影，off 仅支持 --no-arm")
    p.add_argument("--fps", type=int, default=None,
                   help="相机帧率，默认取 config/follow.yaml 的 follow.fps；"
                        "Gemini2 支持 60，高速跟随建议 60")
    p.add_argument("--follow-cfg",
                   default=None,
                   help="自定义跟随参数；未指定时使用 follow.yaml 和相机对应参数")
    p.add_argument("--grasp-cfg",
                   default=str(PROJECT_ROOT / "config" / "grasp.yaml"),
                   help="捏合→夹爪映射配置文件路径")
    p.add_argument("--detector-backend", default=os.environ.get("REBOT_DETECTOR_BACKEND", "cpu"),
                   choices=["auto", "gpu", "cpu"],
                   help="手掌检测推理后端：默认读取 REBOT_DETECTOR_BACKEND，未设置时用 cpu；gpu=强制GPU；"
                        "auto=优先GPU，初始化失败时回退CPU")
    p.add_argument("--color-exposure", type=float, default=None, metavar="MS",
                   help="彩色手动曝光（毫秒）：不填=用 follow.yaml 的"
                        " color_exposure_ms（默认 0=自动）。快速挥手时"
                        "MediaPipe 整帧掉检（palm=None）可试 5~8——压运动"
                        "模糊，代价是画面变暗；暗光环境不要用")
    p.add_argument("--no-follow", action="store_true",
                   help="仅捏合夹爪：手臂保持不动（此模式无需手眼标定）")
    p.add_argument("--no-gripper", action="store_true",
                   help="仅手掌跟随：夹爪保持打开（不做捏合控制，减少遮挡）")
    p.add_argument("--no-arm", action="store_true",
                   help="纯视觉演练：不连接机械臂，只验证检测与映射")
    p.add_argument("--home-file", default=None,
                   help="使用指定的 HOME JSON；默认使用 config/home_pose.json")
    p.add_argument("--home-revision", help=argparse.SUPPRESS)
    p.add_argument("--allow-home-limit-recovery", action="store_true",
                   help="允许从软限位外向内移动到近限位 J2 HOME（需先确认路径安全）")
    p.add_argument("--home-j2-command-offset", type=float, default=0.0, metavar="DEG",
                   help="近限位 HOME 的 J2 指令补偿（0~2°）；实际到位仍按示教角检查")
    p.add_argument("--headless", action="store_true",
                   help="无窗口模式，纯视觉按 Ctrl+C 退出")
    p.add_argument("--web-control", action="store_true",
                   help="由本机网页进程接收跟随启停信号，键盘快捷键由网页处理")
    p.add_argument("--web-auto-follow", action="store_true",
                   help="已停用：HOME 到位后需要主动启动跟随")
    args = p.parse_args(argv)
    if args.home_revision is not None and not args.home_file:
        p.error("--home-revision 需要指定 --home-file")
    if args.camera is None:
        args.camera = "d435i" if args.screen_follow else "gemini2"
    if args.camera_serial is not None and (args.web_control or not args.camera_serial.strip()):
        p.error("--camera-serial 仅用于命令行，网页模式请从相机列表选择")
    try:
        validate_jog_speed_cm_s(args.jog_speed_cm_s)
    except ValueError as exc:
        p.error(str(exc))
    if args.screen_center and (not args.screen_follow or args.camera != 'd435i'):
        p.error("--screen-center 仅用于 D435i 六轴屏幕模式")
    if args.screen_follow:
        if args.compliant_follow or args.no_follow or args.allow_home_limit_recovery:
            p.error("屏幕模式仅支持普通 HOME，不兼容柔顺或关闭跟随")
        if not 6 <= args.face_trigger_deg <= 30:
            p.error("--face-trigger-deg 需要在 6–30° 之间")
        args.no_gripper = True
    if args.detector_backend not in ("auto", "gpu", "cpu"):
        p.error("REBOT_DETECTOR_BACKEND 必须为 cpu、gpu 或 auto")
    return args
