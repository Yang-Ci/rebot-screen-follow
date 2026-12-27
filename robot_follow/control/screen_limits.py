"""Directional limits shared by face-only turns and keyboard translation."""
import math

import numpy as np

from robot_follow.control.boundary_home import workspace_braking
from robot_follow.control.table_safety import limit_downward_velocity


def _pure_optical_roll(jacobian, optical_axis):
    """Changing J6 must preserve both TCP position and the camera's heading."""
    if optical_axis is None or jacobian.shape != (6, 6):
        return False
    angular = jacobian[3:, 5]
    # The B601 axis in the URDF is antiparallel to the mounted camera's +Z.
    return (np.linalg.norm(jacobian[:3, 5]) < 1e-10
            and abs(np.linalg.norm(optical_axis) - 1.) < 1e-10
            and min(np.linalg.norm(angular - optical_axis),
                    np.linalg.norm(angular + optical_axis)) < 1e-10)


def _joint_scale(gap, speed):
    if speed <= 1e-6:
        return 1.
    scale = (gap - math.radians(.5)) / (speed * .30)
    return 0. if gap <= math.radians(.6) or scale < .05 else min(1., scale)


def guard_screen_motion(robot, settings, q, measured, tcp, actual, jacobian, dq, *, optical_axis=None):
    """Return guarded joint rates, the unscaled translation and any stop reason."""
    # Check the smaller commanded/measured clearance in the direction of
    # travel. A joint near a limit may always retreat.
    gaps = np.where(dq > 0., robot.q_max - np.maximum(q, measured),
                    np.minimum(q, measured) - robot.q_min)
    scale = 1.
    for i, (gap, speed) in enumerate(zip(gaps, abs(dq))):
        bound = _joint_scale(gap, speed)
        if bound == 1.:
            continue
        if i == 5 and _pure_optical_roll(jacobian, optical_axis):
            # Face-only tracking has no roll target. Preserve pointing when
            # J6 reaches its limit. W/S and manual 90° rolls never enter here.
            dq = dq.copy()
            dq[i] *= bound
            continue
        if not bound:
            return np.zeros_like(dq), np.zeros(3), f'J{i+1}关节限位'
        scale = min(scale, bound)

    # Damping can leave a residual translation even when only rotation was
    # requested. Check the solved Cartesian velocity, not just the desired one.
    velocity = jacobian[:3] @ dq
    wall_scale, wall = workspace_braking(tcp, actual, velocity, settings)
    if wall:
        return np.zeros_like(dq), velocity, wall
    scale = min(scale, wall_scale)
    if velocity[2] < 0.:
        downward, floor = limit_downward_velocity(velocity[2], tcp[2], actual[2])
        if floor or downward / velocity[2] < .05:
            return np.zeros_like(dq), velocity, '桌面高度'
        scale = min(scale, downward / velocity[2])

    return dq * scale, velocity, ''
