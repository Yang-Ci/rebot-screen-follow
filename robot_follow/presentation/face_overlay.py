"""Draw only face outlines on a display copy in original sensor coordinates."""
import cv2


def draw_face_boxes(image, face, other_faces=()):
    for u, v, w, h in other_faces:
        cv2.rectangle(image, (u-w//2, v-h//2), (u+w//2, v+h//2),
                      (185, 185, 185), 1, cv2.LINE_AA)
    if face is not None:
        u, v, w, h, valid = face
        color = (255, 178, 76) if valid else (62, 180, 250)
        cv2.rectangle(image, (u-w//2, v-h//2), (u+w//2, v+h//2), color, 2, cv2.LINE_AA)
