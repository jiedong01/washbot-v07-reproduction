"""Incremental observed-space coverage in a stable, session-local HOME frame.

The old polygon planner produces a path around a *vehicle*. It cannot certify
empty-field observation. This small service keeps observation evidence across
boundary revisions and returns reachable observation frontiers, never unknown
space as a driving goal. Callers must still check the complete Nav2 path.
"""
from collections import deque
import math
import numpy as np


def inside(point, polygon):
    x, y = point
    result = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if (a[1] > y) != (b[1] > y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            result = not result
    return result


def segment_distance(p, a, b):
    dx,dy=float(b[0]-a[0]),float(b[1]-a[1])
    px,py=float(p[0]-a[0]),float(p[1]-a[1])
    t=max(0.,min(1.,(px*dx+py*dy)/max(dx*dx+dy*dy,1e-12)))
    return math.hypot(px-t*dx,py-t*dy)


class CoverageService:
    def __init__(self, resolution=.20, radius=.30, clearance=.12):
        self.resolution, self.margin = resolution, radius+clearance
        self.boundary, self.observed, self.occupied = [], set(), set()
        self.semantic_obstacles=[]
        self.visits, self.failures, self.revisions = [], {}, []
        self.revision = 0
        self.reason = 'no_boundary_evidence'

    def key(self, p):
        return tuple(int(math.floor(float(v)/self.resolution)) for v in p[:2])

    def point(self, key):
        return tuple((v+.5)*self.resolution for v in key)

    def update_boundary(self, polygon, *, evidence, stamp):
        if len(polygon) != 4 or not evidence:
            self.reason = 'three_walls_and_entrance_endpoints_required'
            return False
        self.boundary = [tuple(map(float, p)) for p in polygon]
        self.revision += 1
        self.reason = evidence
        self.revisions.append(dict(revision=self.revision, stamp=stamp,
                                   polygon=self.boundary, evidence=evidence,
                                   retained_observed_cells=len(self.observed)))
        return True

    def observe(self, free, occupied):
        # Newly observed free space may clear a dynamic obstacle. A boundary
        # change does not erase earlier observations or completed progress.
        free, occupied = {self.key(p) for p in free}, {self.key(p) for p in occupied}
        self.observed.update(free | occupied)
        self.occupied.difference_update(free)
        self.occupied.update(occupied)

    def domain(self):
        if not self.boundary:
            return set()
        lo = np.floor(np.min(self.boundary, axis=0)/self.resolution).astype(int)
        hi = np.ceil(np.max(self.boundary, axis=0)/self.resolution).astype(int)
        return {(x, y) for x in range(lo[0], hi[0]+1) for y in range(lo[1], hi[1]+1)
                if inside(self.point((x, y)), self.boundary)}

    def safe(self, p):
        if not self.boundary or not inside(p[:2], self.boundary):
            return False
        if any(segment_distance(p[:2], a, b) < self.margin for a, b in
               zip(self.boundary, self.boundary[1:]+self.boundary[:1])):
            return False
        for polygon in self.semantic_obstacles:
            if inside(p[:2],polygon) or any(segment_distance(p[:2],a,b)<self.margin for a,b in zip(polygon,polygon[1:]+polygon[:1])):return False
        k = self.key(p)
        n = int(math.ceil(self.margin/self.resolution))
        for x in range(k[0]-n, k[0]+n+1):
            for y in range(k[1]-n, k[1]+n+1):
                if math.dist(self.point((x, y)), p[:2]) < self.margin:
                    if (x, y) not in self.observed or (x, y) in self.occupied:
                        return False
        return True

    def reachable(self, pose):
        allowed = {k for k in self.domain() & self.observed-self.occupied if self.safe(self.point(k))}
        start = self.key(pose)
        if start not in allowed:
            close = [k for k in allowed if math.dist(self.point(k), pose[:2]) < .45]
            if not close:
                return set()
            start = min(close, key=lambda k: math.dist(self.point(k), pose[:2]))
        reached, queue = {start}, deque([start])
        while queue:
            x, y = queue.popleft()
            for k in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if k in allowed and k not in reached:
                    reached.add(k)
                    queue.append(k)
        return reached

    def unknown_reachable_domain(self):
        return {k for k in self.domain()-self.observed if
                min(segment_distance(self.point(k),a,b) for a,b in
                    zip(self.boundary,self.boundary[1:]+self.boundary[:1]))>self.margin}

    def next_goal(self, pose):
        unknown = self.unknown_reachable_domain()
        if not unknown:
            return None
        reached = self.reachable(pose)
        candidates = []
        for k in reached:
            if self.failures.get(k, 0) >= 3:
                continue
            p = self.point(k)
            # Observation target in known reachable free space. Visibility is
            # re-evaluated from the next map; no assumed ray-through-obstacle.
            gain = sum(math.dist(p, self.point(u)) < 2.0 for u in unknown)
            if gain and all(math.dist(p, q[:2]) > .45 for q in self.visits[-12:]):
                candidates.append((gain/(1+math.dist(p,pose[:2])), k))
        if not candidates:
            return None
        k = max(candidates)[1]
        p = self.point(k)
        nearest = min(unknown, key=lambda u: math.dist(p,self.point(u)))
        q = self.point(nearest)
        return p+(math.atan2(q[1]-p[1],q[0]-p[0]),)

    def report(self, pose):
        domain = self.domain()
        all_unknown = domain-self.observed
        unknown = self.unknown_reachable_domain()
        reachable = self.reachable(pose)
        return dict(revision=self.revision, boundary=self.boundary, reason=self.reason,
                    complete=bool(domain) and not unknown,
                    reachable_observed_cells=len(reachable), observed_cells=len(domain & self.observed),
                    unknown=[self.point(k) for k in sorted(unknown)],
                    clearance_unobserved=[self.point(k) for k in sorted(all_unknown-unknown)],
                    clearance_unobserved_reason='inside_footprint_clearance_of_measured_boundary; not_safe_to_drive',
                    unreachable=[self.point(k) for k in sorted((domain & self.observed)-reachable-self.occupied)],
                    occupied=[self.point(k) for k in sorted(domain & self.occupied)],
                    residual_reason='occluded_or_no_safe_observation_frontier' if unknown else '',
                    visits=self.visits, boundary_revisions=self.revisions)
