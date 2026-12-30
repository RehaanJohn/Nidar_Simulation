"""Local point-to-line scan matching with a gyro heading prior. Units are metres."""
import numpy as np
from scipy.spatial import cKDTree


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s], [-s, c]])


def rays(scan):
    r = np.asarray(scan.ranges)
    a = scan.angle_min + scan.angle_increment * (np.arange(len(r)) + .5)
    keep = (r >= scan.range_min) & (r < 7.)
    return np.column_stack((r[keep]*np.cos(a[keep]), r[keep]*np.sin(a[keep])))


class Tracker:
    def __init__(self):
        self.key = None
        self.xy = np.zeros(2)
        self.heading = 0.
        self.velocity = np.zeros(2)

    def match(self, pts, heading, dt):
        if len(pts) < 30 or not np.isfinite(heading):
            return None
        xy = self.xy + self.velocity * min(.15, dt)
        if self.key is not None:
            for _ in range(6):
                rel = pts @ rotation(heading)
                cloud = rel + xy
                dist, idx = self.tree.query(cloud)
                good = dist < .14
                if good.sum() < max(25, len(pts)*.4):
                    return None
                n = self.normals[idx[good]]
                residual = ((self.points[idx[good]]-cloud[good])*n).sum(axis=1)
                r = rel[good]
                jac = np.column_stack((n, r[:, 0]*n[:, 1]-r[:, 1]*n[:, 0]))
                w = .02 / np.maximum(.02, np.abs(residual))
                a = jac.T*w
                dx = np.linalg.solve(a@jac+np.diag([3., 3., 100.]), a@residual)
                xy += dx[:2]
                heading += dx[2]
                if np.linalg.norm(dx) < .0005:
                    break
            if np.linalg.norm(xy-self.xy) > .15 or np.median(abs(residual)) > .045:
                return None
        if self.key is None or np.linalg.norm(xy-self.key) > .25 or abs(heading-self.angle) > .42:
            p = pts @ rotation(heading)+xy
            tangent = p[2:]-p[:-2]
            norms = np.linalg.norm(tangent, axis=1)
            ok = (norms > .01) & (norms < .25)
            if ok.sum() < 20:
                return None
            self.points = p[1:-1][ok]
            self.normals = (tangent[ok]/norms[ok, None]) @ rotation(np.pi/2)
            self.tree = cKDTree(self.points)
            self.key, self.angle = xy.copy(), heading
        self.velocity = .6*self.velocity + .4*(xy-self.xy)/max(.05, dt)
        self.xy, self.heading = xy, heading
        return xy, heading
