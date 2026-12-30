"""Rolling sensor observations in the fixed launch frame. No world-file input."""
import math
import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from .fence import LEFT, RIGHT, GATE, TOP, CLEAR

CELL = .025
ORIGIN = np.array([-1., -1.])
SIZE = 680


def cell(xy):
    return np.rint((xy-ORIGIN)/CELL).astype(int)


def metres(indices):
    return np.column_stack([indices%SIZE, indices//SIZE])*CELL+ORIGIN


class Search:
    def __init__(self):
        self.hits = np.zeros((SIZE,SIZE), np.uint8)
        self.seen = np.zeros_like(self.hits)
        self.visits = np.zeros_like(self.hits)
        self.black = []
        self.people = {}
        y,x = np.ogrid[:SIZE,:SIZE]
        x,y = x*CELL+ORIGIN[0], y*CELL+ORIGIN[1]
        self.inside = ((x>=LEFT+CLEAR)&(x<=RIGHT-CLEAR)&(y>=GATE+CLEAR)&(y<=TOP-CLEAR))
        self.arena = ((x>LEFT)&(x<RIGHT)&(y>GATE)&(y<TOP))

    def observe(self, xy, points):
        # Only rays between nearby endpoints clear space, never fill a shadow
        # between a distant return and the edge of a nearer wall.
        start = tuple(cell(xy))
        ends = cell(points)
        mask = np.zeros_like(self.hits)
        for end in ends:
            cv2.line(mask, start, tuple(end), 1, 2)
        cv2.circle(mask, start, 15, 1, -1)
        self.seen |= mask
        cv2.circle(self.visits,start,15,1,-1)
        self.hits = cv2.subtract(self.hits, mask)
        valid = ends[((ends>=0)&(ends<SIZE)).all(axis=1)]
        self.hits[valid[:,1],valid[:,0]] = np.minimum(12,self.hits[valid[:,1],valid[:,0]]+4)

    def save(self, directory):
        grid = np.where(self.seen,254,205).astype(np.uint8)
        grid[self.hits>=3] = 0
        if not cv2.imwrite(str(directory/'search.pgm'),grid[::-1]):
            raise IOError('Could not write search grid')
        (directory/'search.yaml').write_text(
            f'image: search.pgm\nresolution: {CELL}\n'
            f'origin: [{ORIGIN[0]-CELL/2}, {ORIGIN[1]-CELL/2}, 0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

    def plan(self, xy, yaw, home=None):
        obstacle = self.hits>=3
        # Retain a core even when the camera turns away. Live lidar supplies
        # the actual outer surface. Avoid inflating the same object twice.
        for centre in self.people.values():
            cv2.circle(obstacle.view(np.uint8),tuple(cell(centre)),8,1,-1)
        clear = cv2.distanceTransform((~obstacle).astype(np.uint8),cv2.DIST_L2,cv2.DIST_MASK_PRECISE)*CELL
        safe = (clear>=.412)&self.inside&(self.seen!=0)
        vertices = np.flatnonzero(safe)
        if not len(vertices):
            return []
        coords = metres(vertices)
        separation = np.linalg.norm(coords-xy,axis=1)
        start = separation.argmin()
        if separation[start]>.09:
            return []
        # Sparse 8-neighbour graph, with a clearance penalty near wall tips.
        ids = np.full(SIZE*SIZE,-1,np.int32)
        ids[vertices] = np.arange(len(vertices))
        rows, cols, costs = [], [], []
        for dx,dy in ((1,0),(0,1),(1,1),(-1,1)):
            adj = vertices+dx+dy*SIZE
            keep = (ids[adj]>=0)&(ids[vertices+dx]>=0)&(ids[vertices+dy*SIZE]>=0)
            i,j = vertices[keep],adj[keep]
            rows.append(ids[i])
            cols.append(ids[j])
            space = np.minimum(clear.ravel()[i],clear.ravel()[j])
            costs.append(math.hypot(dx,dy)*CELL*(1+3*np.maximum(0,.5-space)/.09))
        graph = csr_matrix((np.concatenate(costs), (np.concatenate(rows), np.concatenate(cols))),
                           shape=(len(vertices),len(vertices)))
        distance, parent = dijkstra(graph, directed=False, indices=start, return_predecessors=True)
        if home is not None:
            goal = np.argmin(np.where(np.isfinite(distance),np.linalg.norm(coords-home,axis=1),np.inf))
            if np.linalg.norm(coords[goal]-home)>.10:
                return []
        else:
            # Prefer reachable viewpoints close to undiscovered interior cells.
            unknown = (self.arena & (self.seen==0)).astype(np.float32)
            gain = cv2.boxFilter(unknown,-1,(105,105),normalize=False).ravel()[vertices]
            nearby = cv2.boxFilter(unknown,-1,(43,43),normalize=False).ravel()[vertices]
            turn = np.arctan2(coords[:,1]-xy[1],coords[:,0]-xy[0])-yaw
            score = (gain+4*nearby)/(1+distance+.35*(1-np.cos(turn)))
            valid = (separation>.40)&(self.visits.ravel()[vertices]==0)&(gain>20)&np.isfinite(distance)
            for old in self.black:
                valid &= np.linalg.norm(coords-old,axis=1)>.4
            if not valid.any():
                return []
            goal = np.argmax(np.where(valid,score,-1))
        route = []
        while goal != start:
            route.append(coords[goal])
            goal = parent[goal]
            if goal < 0:
                return []
        return route[::-1]
