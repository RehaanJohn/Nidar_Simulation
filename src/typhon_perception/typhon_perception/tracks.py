"""Associate repeat observations in the launch frame, independent of camera yaw."""
import math
import numpy as np


def project(box, scan, pose):
    x1, y1, x2, y2, confidence, cls = box
    if (cls != 0 or confidence < .65 or x2-x1 < 12 or y2-y1 < 30
            or x1 < 4 or x2 > 636 or y1 > 210):
        return None
    # Camera is 18 cm forward, pitched down 0.18 radians.
    forward = math.cos(.18)-((y1+y2)/2-240)/320*math.sin(.18)
    slope = (320-(x1+x2)/2)/(320*forward)
    x, y, yaw = pose
    dx, dy = scan.T
    angular = np.arctan2(dy, dx-.18)
    hit = (dx>.25) & (abs(angular-math.atan(slope)) < min(.10,(x2-x1)/1200))
    if hit.sum()<2:
        return None
    # Median of the closest consistent surface in the centre of the box.
    depth = float(np.quantile(dx[hit],.35))+.22
    if depth>5:
        return None
    lateral = slope*(depth-.18)
    return np.array([x+depth*math.cos(yaw)-lateral*math.sin(yaw),
                     y+depth*math.sin(yaw)+lateral*math.cos(yaw)])


class Tracks:
    def __init__(self):
        self.frame = 0
        self.tracks = []
        self.confirmed = 0

    def update(self, observations):
        self.frame += 1
        self.tracks = [t for t in self.tracks if t['id'] or self.frame-t['last']<=5]
        improved = []
        for xy, confidence in sorted(observations, key=lambda item: -item[1]):
            if not np.isfinite(xy).all():
                continue
            track = min(self.tracks, key=lambda t: np.linalg.norm(t['xy']-xy), default=None)
            if track is None or np.linalg.norm(track['xy']-xy) > .95:
                track = dict(xy=xy, id=None, score=0., hits=[], last=-1)
                self.tracks.append(track)
            if track['last']==self.frame:
                continue
            track['last'] = self.frame
            track['xy'] = .8*track['xy']+.2*xy
            track['hits'] = [v for v in track['hits'] if self.frame-v<5]+[self.frame]
            if not track['id'] and len(track['hits'])>=3:
                self.confirmed += 1
                track['id'] = f'H{self.confirmed:02}'
            if track['id'] and confidence>track['score']:
                track['score'] = confidence
                improved.append(track['id'])
        return improved

    def report(self):
        return [dict(id=t['id'], xy=t['xy'].tolist(), score=t['score'],
                     evidence='evidence/'+t['id']+'.jpg' if t['id'] else '')
                for t in self.tracks if t['id'] or self.frame-t['last']<2]
