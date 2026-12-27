"""Kinematic math used by the visual servo controller."""

import numpy as np


def _damped_solve(J, rhs, damping):
    """Solve (J Jᵀ + λ² I) x = rhs without explicitly inverting a matrix."""
    gram = J @ J.T
    eye = np.eye(gram.shape[0])
    try:
        return np.linalg.solve(gram + damping**2 * eye, rhs)
    except np.linalg.LinAlgError:
        return np.linalg.solve(gram + (10 * damping)**2 * eye, rhs)


def compute_damped_pseudoinverse(J, damping=0.01):
    return _damped_solve(J, J, damping).T


def compute_manipulability(J):
    if J.shape[0] == J.shape[1]:
        # sqrt(det(J Jᵀ)) = |det(J)|. Avoid squaring the condition number.
        return abs(np.linalg.det(J))
    return np.sqrt(max(0.0, np.linalg.det(J @ J.T)))


def solve_joint_velocity(jacobian, twist, settings):
    """Apply the controller's adaptive damping and speed scale to one twist."""
    damping = settings.damping_base
    if settings.damping_adaptive:
        manip = compute_manipulability(jacobian)
        threshold = settings.manipulability_threshold
        if manip < threshold:
            damping *= 1. + (threshold - manip) * 100.
            twist = twist * max(settings.min_manipulability_speed_scale, manip / threshold)
    return jacobian.T @ _damped_solve(jacobian, twist, damping)


def rotation_matrix_to_axis_angle(R):
    theta = np.arccos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0))
    if abs(theta) < 1e-6:
        return np.zeros(3)
    if abs(np.pi - theta) < 1e-3:
        S = (R + np.eye(3)) / 2.0
        axis = np.array([np.sqrt(max(S[0, 0], 0.0)),
                         np.sqrt(max(S[1, 1], 0.0)),
                         np.sqrt(max(S[2, 2], 0.0))])
        axis[1] = np.copysign(axis[1], R[0, 1] + R[1, 0])
        axis[2] = np.copysign(axis[2], R[0, 2] + R[2, 0])
        n = np.linalg.norm(axis)
        if n < 1e-9:
            return np.zeros(3)
        return theta * axis / n
    k = 1 / (2 * np.sin(theta)) * np.array([
        R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return theta * k


def compute_orientation_error(R_current, R_desired):
    return rotation_matrix_to_axis_angle(R_desired @ R_current.T)


def skew(v):
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def camera_velocity_to_tcp(v_camera, T_tcp_camera):
    """相机系速度 → TCP 系速度（速度伴随变换）"""
    R_tcp_cam = T_tcp_camera[:3, :3]
    t_tcp_cam = T_tcp_camera[:3, 3]
    V = np.zeros((6, 6))
    V[:3, :3] = R_tcp_cam
    V[:3, 3:] = skew(t_tcp_cam) @ R_tcp_cam
    V[3:, 3:] = R_tcp_cam
    return V @ v_camera
