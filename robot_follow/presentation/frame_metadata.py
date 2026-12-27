"""Keep normalized click targets in the same JPEG as their preview outlines.

A small JPEG comment travels through the existing atomic file replacement.
No untrusted text is copied into an HTTP header and no face images are saved
outside the existing preview lifecycle.
"""
import json
import struct

_PREFIX = b'rebot-boxes:'
_MARKER = b'\xff\xd8\xff\xfe'


def label_preview(jpeg, boxes, width, height, observed_at, turns=0):
    if not observed_at or not jpeg.startswith(b'\xff\xd8'):
        return jpeg
    rects = [[int(i), round(u/width, 5), round(v/height, 5), round(w/width, 5), round(h/height, 5)]
             for i, u, v, w, h in boxes[:24]]
    payload = _PREFIX + json.dumps([float(observed_at), rects, turns], separators=(',', ':')).encode('ascii')
    return _MARKER + struct.pack('!H', len(payload)+2) + payload + jpeg[2:]


def preview_boxes(jpeg, now):
    if not jpeg.startswith(_MARKER) or not jpeg.startswith(_PREFIX, 6):
        return None
    end = 4 + int.from_bytes(jpeg[4:6], 'big')
    if end > min(len(jpeg), 2048):
        return None
    try:
        timestamp, boxes, turns = json.loads(jpeg[6+len(_PREFIX):end])
        if (not 0. <= now-timestamp < .35 or not isinstance(boxes, list) or len(boxes) > 24
                or type(turns) is not int or not 0 <= turns <= 3):
            return None
        for box in boxes:
            key, x, y, w, h = box
            if (type(key) is not int or not 0 < key < 2**24 or not 0 <= x <= 1 or not 0 <= y <= 1
                    or not 0 < w <= 2 or not 0 < h <= 2):
                return None
        return json.dumps(dict(boxes=boxes, turns=turns), separators=(',', ':'), allow_nan=False)
    except (ValueError, TypeError, OverflowError, RecursionError):
        return None
