"""CPU face detectors. Both return (left, top, width, height) in input pixels."""
import os
from pathlib import Path

import cv2
import numpy as np


class YuNet:
    """OpenCV FaceDetectorYN with a local YuNet ONNX model.

    REBOT_FACE_MODEL must reference a compatible local file, for example
    face_detection_yunet_2023mar.onnx. Input is an upright uint8 BGR image.
    Each OpenCV detection has 15 floats: xywh, five landmark pairs and score.
    Only the box is needed. No download, CUDA or MediaPipe runtime is used.
    """
    SCORE = .9

    def __init__(self, path):
        path = Path(path).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f'找不到 REBOT_FACE_MODEL 指定的 YuNet 模型 {path}')
        if not hasattr(cv2, 'FaceDetectorYN'):
            raise RuntimeError('当前 OpenCV 缺少 FaceDetectorYN，请安装支持 YuNet 的 OpenCV')
        self.size = (640, 480)
        try:
            self.model = cv2.FaceDetectorYN.create(str(path), '', self.size, self.SCORE, .3)
            # OpenCV may accept a generic ONNX graph and fail only on detect.
            # Probe it before hardware initialization, with no camera access.
            self.boxes(np.zeros((480, 640, 3), dtype=np.uint8))
        except cv2.error as exc:
            raise RuntimeError(f'OpenCV 无法运行 YuNet 模型 {path}，请核对版本和模型格式') from exc

    def boxes(self, image):
        size = image.shape[1], image.shape[0]
        if size != self.size:
            self.model.setInputSize(size)
            self.size = size
        _, detections = self.model.detect(image)
        if detections is None:
            return []
        if detections.ndim != 2 or detections.shape[1] != 15:
            raise RuntimeError('YuNet 返回的检测结果格式无效')
        return [tuple(map(float, row[:4])) for row in detections if self.SCORE <= row[14] <= 1.]

    def close(self):
        self.model = None


def mediapipe_detector_type():
    """Validate the solutions API without constructing a GPU context."""
    try:
        from mediapipe.python.solutions.face_detection import FaceDetection
    except ImportError as exc:
        raise RuntimeError('缺少 MediaPipe FaceDetection，请安装兼容版本或运行 python tools/install_models.py，也可设置 REBOT_FACE_MODEL '
                           '指向本地 YuNet ONNX 模型') from exc
    return FaceDetection


def selected_face_model():
    # Preserve a working MediaPipe setup. A clean environment with just the
    # screen requirements can use the included YuNet weights without copying.
    if 'REBOT_FACE_MODEL' in os.environ:
        return os.environ['REBOT_FACE_MODEL']  # An explicit empty value opts into MediaPipe.
    root = Path(__file__).resolve().parents[2]
    name = 'face_detection_yunet_2023mar.onnx'
    local = root / 'config' / name
    if local.is_file():
        return str(local)
    try:
        mediapipe_detector_type()
    except (RuntimeError, OSError):
        return str(root / 'assets/face-models' / name)
    return ''


def create_detectors():
    model = selected_face_model()
    if model:
        return YuNet(model), None
    FaceDetection = mediapipe_detector_type()
    detector = FaceDetection(model_selection=1, min_detection_confidence=.65)
    try:
        return detector, FaceDetection(model_selection=0, min_detection_confidence=.65)
    except Exception:
        detector.close()
        raise


def detect_boxes(detector, near_detector, bgr):
    if isinstance(detector, YuNet):
        return detector.boxes(bgr)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    faces = detector.process(rgb).detections
    if not faces and near_detector is not None:
        faces = near_detector.process(rgb).detections
    h, w = bgr.shape[:2]
    boxes = []
    for face in faces or ():
        box = face.location_data.relative_bounding_box
        boxes.append((w * box.xmin, h * box.ymin, w * box.width, h * box.height))
    return boxes
