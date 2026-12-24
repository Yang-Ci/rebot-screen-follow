"""Nearest-face RGB-D observations for the wrist-mounted display."""
import math
import time

import cv2
import numpy as np

from robot_follow.perception.depth_sampling import get_median_depth
from robot_follow.perception.pipeline import HandFrame


# Screen control only uses direction. Keep the hand pipeline's depth gate separate.
FACE_MAX_DEPTH_M = 2.0
SWITCH_MARGIN_M = .06
REACQUIRE_S = .15


class FacePipeline:
    sample_palm_interior = False

    def __init__(self, project, detector=None):
        self.reset()
        self.near_detector = None
        if detector is None:
            from mediapipe.python.solutions.face_detection import FaceDetection
            detector = FaceDetection(model_selection=1, min_detection_confidence=.65)
            try:
                self.near_detector = FaceDetection(model_selection=0, min_detection_confidence=.65)
            except Exception:
                detector.close()
                raise
        self.detector = detector
        self.project = project

    def close(self):
        try:
            self.detector.close()
        finally:
            if self.near_detector is not None:
                self.near_detector.close()

    def reset(self, depth_filter=None):
        self.previous = None
        self.last_seen = 0.

    def _select(self, candidates, now):
        # Never feed a previous pixel or depth into the controller.
        valid = [c for c in candidates if c['z3d'] > 0]
        if not valid:
            return candidates[0]  # orange marker only
        nearest = min(valid, key=lambda c: c['distance'])
        prev = self.previous
        if prev is not None and now - self.last_seen < REACQUIRE_S:
            def separation(c):
                return math.hypot(c['u'] - prev['u'], c['v'] - prev['v'])

            incumbent = min(valid, key=separation)
            if separation(incumbent) <= .75 * max(prev['width'], incumbent['width']):
                # Avoid alternating when the distances differ only by sensor noise.
                if incumbent['distance'] <= nearest['distance'] + SWITCH_MARGIN_M:
                    nearest = incumbent
            elif nearest['distance'] > prev['distance'] + SWITCH_MARGIN_M:
                # A single missed foreground detection must not select a bystander.
                return None
        self.previous = nearest
        self.last_seen = now
        return nearest

    def process(self, color_image, depth_raw, depth_scale):
        rgb = cv2.cvtColor(color_image, cv2.COLOR_BGR2RGB)
        faces = self.detector.process(rgb).detections
        if not faces and self.near_detector is not None:
            faces = self.near_detector.process(rgb).detections
        finished = time.perf_counter()
        if not faces:
            return HandFrame(None, None, finished, face_missing=True)
        h, w = color_image.shape[:2]
        aligned = depth_raw is not None and depth_raw.shape == (h, w)
        candidates = []
        for face in faces:
            box = face.location_data.relative_bounding_box
            u = round(w * (box.xmin + box.width / 2))
            v = round(h * (box.ymin + box.height / 2))
            if not (0 <= u < w and 0 <= v < h):
                continue
            width, height = round(w * box.width), round(h * box.height)
            # Limit the expanding depth patch to the interior of this face.
            patch = min(5, max(1, min(width, height) // 8))
            z = (get_median_depth(depth_raw, depth_scale, u, v, patch=patch,
                                  max_depth_m=FACE_MAX_DEPTH_M) if aligned else 0.)
            x, y, z = self.project(u, v, z)
            candidates.append(dict(u=u, v=v, width=width, height=height, lost=0,
                                   x3d=x, y3d=y, z3d=z, distance=math.hypot(x, y, z),
                                   depth_status='人脸' if z > 0 else '人脸深度无效'))
        track = self._select(candidates, finished) if candidates else None
        if track is None:
            return HandFrame(None, None, finished)
        track['others'] = tuple((c['u'], c['v'], c['width'], c['height'])
                                for c in candidates if c is not track)
        return HandFrame(track, None, finished, pixel=(track['u'], track['v']))


def draw_face(image, track, cx, cy):
    cv2.drawMarker(image, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 24)
    label = 'Waiting for a valid face'
    if track:
        cv2.circle(image, (track['u'], track['v']), 14, (0, 220, 255), 2)
        x, y, z = (track[key] for key in ('x3d', 'y3d', 'z3d'))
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
    angle = np.degrees(np.arctan2(np.hypot(track['x3d'], track['y3d']), track['z3d']))
    return prefix + f"{angle:.1f}° · {track['distance']:.2f} m"
