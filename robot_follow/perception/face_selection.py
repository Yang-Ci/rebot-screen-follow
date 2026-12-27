"""Short-lived geometric tracks, without identity recognition or saved images."""
from collections import deque
from dataclasses import dataclass
import math

SWITCH_MARGIN_M = .06
SWITCH_DWELL_S = .09
MISSING_HOLD_S = .15
TRACK_GAP_S = .24
MAX_TRACKS_PER_FRAME = 24


@dataclass
class _Track:
    box: dict
    seen: float
    du: float = 0.
    dv: float = 0.

    def cost(self, face, now):
        # Rank nearby boxes by predicted centre, overlap and depth continuity.
        old = self.box
        age = now - self.seen
        w, h = old['width'], old['height']
        dx = abs(face['u'] - old['u'] - self.du*age)
        dy = abs(face['v'] - old['v'] - self.dv*age)
        dz = abs(face['z3d'] - old['z3d'])
        if (dz > .18 + .8*age or not .5 <= face['width']/w <= 2.
                or not .5 <= face['height']/h <= 2.):
            return math.inf
        offset = math.hypot(dx/w, dy/h)
        if offset > .75 + age:
            return math.inf
        overlap = 1.
        for d, a, b in ((dx, w, face['width']), (dy, h, face['height'])):
            overlap *= max(0., min(a, b, .5*(a+b)-d))
        iou = overlap / (w*h + face['width']*face['height'] - overlap)
        return offset + .35*(1.-iou) + dz/.18

    def update(self, face, now):
        dt = max(.02, now-self.seen)
        self.du = .5*(self.du + (face['u']-self.box['u'])/dt)
        self.dv = .5*(self.dv + (face['v']-self.box['v'])/dt)
        self.box, self.seen = face, now


class FaceSelector:
    """Only an observed RGB-D point may leave this selector as a valid target."""

    def __init__(self):
        self.serial = 0
        self.locked = 0
        self.requests = deque(maxlen=1)
        self.reset()

    def reset(self):
        self.tracks = {}
        self.current = self.challenger = None
        self.seen = self.since = 0.
        self.boxes = ()
        self.requests.clear()
        # Reconnect clears associations. Keep the lock and do not recycle
        # its ID, so a different user cannot silently take its place.

    def request(self, number, deadline):
        # Producer is the servo thread. Only vision writes tracking state.
        self.requests.append((number, deadline))

    def _associate(self, valid, now):
        self.tracks = {k: t for k, t in self.tracks.items() if 0 <= now-t.seen <= TRACK_GAP_S}
        matches = sorted((track.cost(face, now), key, i)
                         for key, track in self.tracks.items() for i, face in enumerate(valid))
        found, assigned = {}, set()
        locked_match = None
        if self.locked in self.tracks:
            # A lock requires mutual, unambiguous best matches. If the best
            # candidate is contested, never fall through to a worse candidate.
            best = next((m for m in matches if m[1] == self.locked and math.isfinite(m[0])), None)
            if best is not None:
                cost, key, index = best
                if not any((other == key or j == index) and (other, j) != (key, index)
                           and score < cost + .10 for score, other, j in matches):
                    locked_match = index
        for cost, key, i in matches:
            if not math.isfinite(cost):
                break
            if key in found or i in assigned:
                continue
            if key == self.locked and i != locked_match:
                continue
            self.tracks[key].update(valid[i], now)
            found[key] = valid[i]
            assigned.add(i)
        for i, face in enumerate(valid):
            if i not in assigned:
                self.serial += 1
                self.tracks[self.serial] = _Track(face, now)
                found[self.serial] = face
        for key, face in found.items():
            face['track_id'] = key
        self.boxes = tuple((key, f['u'], f['v'], f['width'], f['height']) for key, f in found.items())
        return found

    def select(self, candidates, now):
        valid = [c for c in candidates if c['z3d'] > 0.]
        if len(valid) > MAX_TRACKS_PER_FRAME:
            valid = sorted(valid, key=lambda c: c['distance'])[:MAX_TRACKS_PER_FRAME]
        if self.requests:
            key, deadline = self.requests.popleft()
            if now <= deadline:
                self.locked = key
                self.current = self.challenger = None
        found = self._associate(valid, now)
        if self.locked:
            return found.get(self.locked)
        if not found:
            self.challenger = None
            return candidates[0] if candidates else None  # invalid depth marker
        nearest = min(found, key=lambda k: found[k]['distance'])
        current = found.get(self.current)
        if current is None and self.current and now-self.seen < MISSING_HOLD_S:
            self.challenger = None
            return None
        if current and found[nearest]['distance'] + SWITCH_MARGIN_M < current['distance']:
            if self.challenger != nearest:
                self.challenger, self.since = nearest, now
            if now-self.since < SWITCH_DWELL_S:
                nearest = self.current
            else:
                self.challenger = None
        else:
            self.challenger = None
            if current:
                nearest = self.current
        self.current, self.seen = nearest, now
        return found[nearest]
