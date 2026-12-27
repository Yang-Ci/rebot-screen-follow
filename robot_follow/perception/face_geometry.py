"""Map upright detector results to the D435i's native, depth-aligned RGB grid."""
import math

import cv2
import numpy as np

from robot_follow.perception.depth_sampling import MIN_DEPTH_M


FACE_MAX_DEPTH_M = 2.0
# Require a depth cluster rather than accepting an arbitrary median between
# the subject and background. This does not change the palm depth gate.
FACE_CLUSTER_M = .06
_ROLL_HOLD_RAD = math.radians(50.)
_ROTATIONS = (None, cv2.ROTATE_90_COUNTERCLOCKWISE, cv2.ROTATE_180, cv2.ROTATE_90_CLOCKWISE)


def detector_image(bgr, camera_roll_rad, previous_turns):
    """Correct image roll in 90° steps, with 5° hysteresis at each boundary."""
    turns = 0
    if camera_roll_rad is not None and math.isfinite(camera_roll_rad):
        # Positive roll puts world up on the right of the image.
        offset = math.remainder(camera_roll_rad - previous_turns * math.pi/2, math.tau)
        turns = previous_turns if abs(offset) <= _ROLL_HOLD_RAD else round(camera_roll_rad / (math.pi/2)) % 4
    if turns:
        bgr = cv2.rotate(bgr, _ROTATIONS[turns])
    return bgr, turns


def sensor_box(box, width, height, turns):
    """Invert cv2.rotate on the detected center pixel, including the -1 offset."""
    w, h = (height, width) if turns % 2 else (width, height)
    left, top, bw, bh = box
    cx, cy = left + bw/2, top + bh/2
    if not all(map(math.isfinite, (cx, cy, bw, bh))):
        return None
    x, y, bw, bh = round(cx), round(cy), round(bw), round(bh)
    if not (0 <= x < w and 0 <= y < h and bw > 0 and bh > 0):
        return None
    if turns == 1:
        return width-1-y, x, bh, bw
    if turns == 2:
        return width-1-x, height-1-y, bw, bh
    if turns == 3:
        return y, height-1-x, bh, bw
    return x, y, bw, bh


def face_depth(depth, scale, u, v, width, height):
    """Expand inside the central face area only. Reject sparse or split returns."""
    if depth is None or scale is None or not math.isfinite(scale) or scale <= 0:
        return 0.
    radius = min(5, max(1, min(width, height) // 8))
    max_radius = (min(width, height) - 1) // 2
    h, w = depth.shape
    for r in (radius, radius*2, radius*3):
        if r > max_radius:
            break
        patch = depth[max(0, v-r):min(h, v+r+1), max(0, u-r):min(w, u+r+1)]
        meters = patch.astype(np.float32) * scale
        valid = meters[(meters >= MIN_DEPTH_M) & (meters <= FACE_MAX_DEPTH_M)]
        if valid.size < max(5, .10 * patch.size):
            continue
        median = float(np.median(valid))
        support = np.count_nonzero(np.abs(valid - median) <= FACE_CLUSTER_M)
        if support >= max(5, .60 * valid.size):
            return median
    return 0.
