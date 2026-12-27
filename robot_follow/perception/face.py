"""Nearest-face RGB-D observations for the wrist-mounted display."""
import math
import time

import cv2
import numpy as np

from robot_follow.perception.face_detectors import create_detectors, detect_boxes
from robot_follow.perception.face_geometry import FACE_MAX_DEPTH_M, detector_image, face_depth, sensor_box
from robot_follow.perception.face_selection import FaceSelector
from robot_follow.perception.pipeline import HandFrame
from robot_follow.presentation.face_overlay import draw_face_boxes


class FacePipeline:
    sample_palm_interior = False

    def __init__(self, project, detector=None, *, geometry=None):
        self.geometry = geometry
        self.selector = FaceSelector()
        self.reset()
        self.detector, self.near_detector = create_detectors() if detector is None else (detector, None)
        self.project = project

    def close(self):
        try:
            self.detector.close()
        finally:
            if self.near_detector is not None:
                self.near_detector.close()

    def reset(self, depth_filter=None):
        self.detector_turns = 0
        self.selector.reset()

    def process(self, color_image, depth_raw, depth_scale, *, camera_roll_rad=None):
        upright, self.detector_turns = detector_image(color_image, camera_roll_rad, self.detector_turns)
        faces = detect_boxes(self.detector, self.near_detector, upright)
        finished = time.perf_counter()
        now = time.monotonic()
        if not faces:
            self.selector.select([], now)
            return HandFrame(None, None, finished, face_missing=True)
        h, w = color_image.shape[:2]
        depth = depth_raw if depth_raw is not None and depth_raw.shape == (h, w) else None
        candidates = []
        for face in faces:
            box = sensor_box(face, w, h, self.detector_turns)
            if box is None:
                continue
            u, v, width, height = box
            z = face_depth(depth, depth_scale, u, v, width, height)
            x, y, z = self.project(u, v, z) if z > 0. else (0., 0., 0.)
            if not all(map(math.isfinite, (x, y, z))) or not 0. < z <= FACE_MAX_DEPTH_M:
                x = y = z = 0.
            candidates.append(dict(u=u, v=v, width=width, height=height, lost=0,
                                   x3d=x, y3d=y, z3d=z, distance=math.hypot(x, y, z),
                                   depth_status='人脸' if z > 0 else '人脸深度无效'))
        track = self.selector.select(candidates, now)
        if track is not None and track['z3d'] > 0 and self.geometry is not None:
            try:
                track['aim'] = self.geometry.aim((track['x3d'], track['y3d'], track['z3d']))
            except ValueError:
                track = None  # Never fall back to a different pointing reference mid-run.
        others = tuple((c['u'], c['v'], c['width'], c['height'])
                       for c in candidates if c is not track)
        if track is None:
            return HandFrame(None, None, finished, other_faces=others)
        track['others'] = others
        return HandFrame(track, None, finished, pixel=(track['u'], track['v']), other_faces=others)


def draw_face(image, track, cx, cy):
    draw_face_boxes(image, preview_target(track))
    label = 'Waiting for a valid face'
    if track:
        x, y, z = track.get('aim', (track['x3d'], track['y3d'], track['z3d']))
        angle = np.degrees(np.arctan2(np.hypot(x, y), z))
        label = f'Face: {angle:.1f} deg  {z:.2f} m' if z > 0 else 'Face: no depth'
    cv2.putText(image, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 220, 255), 2)


def preview_target(track):
    """Screen-space geometry for this exact RGB frame, in original pixels."""
    if track is None:
        return None
    return (track['u'], track['v'], track['width'], track['height'], track['z3d'] > 0)


def face_status(track, missing):
    if track is None:
        return '等待人脸' if missing else '等待目标或人脸越界'
    count = 1 + len(track['others'])
    prefix = f'{count} 张脸 · ' if count > 1 else ''
    if track['z3d'] <= 0:
        return prefix + '深度无效或超出范围'
    x, y, z = track.get('aim', (track['x3d'], track['y3d'], track['z3d']))
    angle = np.degrees(np.arctan2(np.hypot(x, y), z))
    return prefix + f"{angle:.1f}° · {track['distance']:.2f} m"
