"""Camera-confirmed coverage over 25-cm surface bins and connected viewpoints."""
from collections import deque
import math

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from osp_mission._r32_navigation_core import Grid, connected_nav_cells
from osp_mission.adaptive_faces import indices
from osp_mission.grid_travel import travel_distances
from osp_mission.r32_drive import in_map
from osp_mission.wall_coverage_map import WallCoverageMap

COS55 = math.cos(math.radians(55))
COS60 = .5


def camera_ranges(width):
    if width >= 1000:
        return 4.2, 3.6
    if width >= 500:
        return 3.2, 2.6
    return 3., 2.5


def coarse_grid(grid):
    factor = max(1, int(round(.25/grid.resolution)))
    h, w = grid.cells.shape
    array = np.pad(grid.cells, ((0, -h % factor), (0, -w % factor)), constant_values=-1)
    blocks = array.reshape(array.shape[0]//factor, factor, -1, factor)
    blocked = (blocks > 25).any(axis=(1, 3))
    known = ((blocks >= 0) & (blocks <= 25)).sum(axis=(1, 3)) >= factor**2/2
    return Grid(np.where(blocked, 100, np.where(known, 0, -1)).astype(np.int8),
                factor*grid.resolution, grid.origin)


def closed_sector(angles):
    angles = np.sort(np.asarray(angles) % math.tau)
    gaps = np.diff(np.r_[angles, angles[0]+math.tau])
    k = int(gaps.argmax())
    width = math.tau-gaps[k]
    return width, float(math.remainder(angles[(k+1) % len(angles)]+width/2, math.tau))


def free_rays(grid, a, b):
    if not len(b):
        return np.array([], dtype=bool)
    vectors = b-a
    steps = max(2, math.ceil(np.linalg.norm(vectors, axis=1).max()/(.8*grid.resolution)))
    fraction = np.linspace(0., 1., steps+1)
    points = a + fraction[None, :, None] * vectors[:, None, :]
    r, c = indices(grid, points.reshape(-1, 2))
    inside = ((r >= 0) & (r < grid.cells.shape[0]) & (c >= 0) & (c < grid.cells.shape[1]))
    valid = np.zeros(len(r), bool)
    values = grid.cells[r[inside], c[inside]]
    valid[inside] = (values >= 0) & (values <= 25)
    return valid.reshape(len(b), -1).all(axis=1)


def odom_xy(point, transform):
    x, y, yaw = transform
    c, s = math.cos(yaw), math.sin(yaw)
    return (x+c*point[0]-s*point[1], y+s*point[0]+c*point[1])


class Discrete360GuardPlanner:
    def __init__(self):
        self.stage = 1
        self.fallback = False
        self.guards = []
        self.seen = set()
        self.near = set()
        self.attempted = set()
        self.scan_faces = None
        self.blocked = []
        self.width = 250
        self.faces = WallCoverageMap()
        self.grid = None
        self.coarse = None
        self.cache = None

    @property
    def range(self):
        return camera_ranges(self.width)[1]

    def update(self, raw, objects, now):
        if self.cache is not None and now-self.cache < 2. and self.grid.cells.shape == raw.cells.shape and self.grid.origin == raw.origin:
            return
        self.cache = now
        if self.faces.fitted_grid is not None and self.faces.fitted_grid.origin == raw.origin and np.array_equal(
                self.faces.fitted_grid.cells, raw.cells):
            return
        self.grid = Grid(np.where(objects.virtual, 100, raw.cells), raw.resolution, raw.origin)
        self.coarse = coarse_grid(self.grid)
        free = (self.grid.cells >= 0) & (self.grid.cells <= 25)
        self.clearance = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]*raw.resolution
        self.faces.update(raw, objects)

    def observed(self, pose, hfov, omega, fps):
        if (self.grid is None or not len(self.faces.xyz) or not math.isfinite(omega)
                or abs(omega) > (.25 if fps <= 6.5 else .50)):
            return
        xy = np.array(pose[:2])
        delta = self.faces.xyz-xy
        radius = np.linalg.norm(delta, axis=1)
        bearing = np.arctan2(delta[:, 1], delta[:, 0])
        pointing = np.abs(np.remainder(bearing-pose[2]+math.pi, math.tau)-math.pi)
        dot = -np.einsum('ij,ij->i', delta, self.faces.normals)
        ids = np.flatnonzero((radius <= self.range) & (radius > .12) &
                             (pointing <= hfov/2) & (dot >= COS60*radius))
        visible = self.visible_rays(xy, ids)
        for k in visible:
            key = self.faces.keys[k]
            if self.scan_faces is not None:
                self.scan_faces.add(key)
            if dot[k] >= COS55*radius[k]:
                self.seen.add(key)
                if radius[k] <= .65*self.range:
                    self.near.add(key)

    def visible_rays(self, xy, ids):
        end = self.faces.xyz[ids]+self.faces.normals[ids]*max(.09, 1.5*self.grid.resolution)
        return ids[free_rays(self.grid, xy, end)]

    def begin_scan(self):
        self.scan_faces = set()

    def end_scan(self, scanned, guard_odom, record_guard):
        if scanned and self.scan_faces is not None:
            self.attempted.update(self.scan_faces)
            if record_guard:
                self.guards.append(guard_odom)
        self.scan_faces = None

    def reject(self, point_odom, elapsed):
        self.blocked.append((tuple(point_odom), elapsed+45.))

    def shadow_faces(self):
        observed = self.near if self.fallback else self.seen | self.attempted
        remaining = {i for i, key in enumerate(self.faces.keys) if key not in observed}
        valid = []
        while remaining:
            group = [remaining.pop()]
            queue = deque(group)
            while queue:
                i = queue.popleft()
                for j in self.faces.neighbors[i]:
                    if (j in remaining and self.faces.owners[j] == self.faces.owners[i] and
                            self.faces.normals[i]@self.faces.normals[j] >= COS55):
                        remaining.remove(j)
                        group.append(j)
                        queue.append(j)
            if len(group) >= 2:
                normal = self.faces.normals[group].mean(axis=0)
                tangent = np.array([-normal[1], normal[0]]) / np.linalg.norm(normal)
                if np.ptp(self.faces.xyz[group] @ tangent) >= .15-1e-8:
                    valid.extend(group)
        return np.asarray(sorted(valid), dtype=int)

    def candidates(self, cost, pose, elapsed, transform):
        grid = self.coarse
        free = grid.cells == 0
        start = grid.index(*pose[:2])
        if not grid.inside(*start):
            return None
        # The current base may straddle a coarse cell marked occupied by a leg.
        # A fine connected Nav2 cell is still required at every endpoint.
        allowed = free.copy()
        allowed[start] = True
        length = travel_distances(allowed, *start, grid.resolution)
        rows, cols = np.where(free & np.isfinite(length))
        if not len(rows):
            return None
        cos, sin = math.cos(grid.origin[2]), math.sin(grid.origin[2])
        points = ((np.column_stack((cols, rows))+.5)*grid.resolution
                  @ np.array([[cos, sin], [-sin, cos]]) + grid.origin[:2])
        r, c = indices(self.grid, points)
        u, v = indices(cost, points)
        nav = connected_nav_cells(cost, pose)
        good = ((u >= 0) & (v >= 0) & (u < nav.shape[0]) & (v < nav.shape[1]))
        good &= ((r >= 0) & (c >= 0) & (r < self.grid.cells.shape[0]) & (c < self.grid.cells.shape[1]))
        ids = np.flatnonzero(good)
        ids = ids[nav[u[ids],v[ids]] & (cost.cells[u[ids],v[ids]] == 0)]
        self.blocked = [(p, until) for p, until in self.blocked if elapsed < until]
        for point, _ in self.blocked:
            center = in_map(('odom', *point), transform)
            ids = ids[np.linalg.norm(points[ids]-center, axis=1) >= .60]
        frontier = ndimage.binary_dilation(grid.cells < 0) & free
        frontier_gain = ndimage.uniform_filter(frontier.astype(float), size=9)
        return (points[ids], length[rows[ids],cols[ids]], self.clearance[r[ids],c[ids]],
                frontier_gain[rows[ids],cols[ids]])

    def choose(self, cost, pose, transform, elapsed, remaining):
        if self.grid is None:
            return None
        if elapsed >= 210.:
            self.stage = 2
        data = self.candidates(cost, pose, elapsed, transform)
        if data is None:
            return None
        xy, travel, clearance, frontier = data
        keep = (travel >= .25) & (travel/.28 + 4. <= remaining)
        xy, travel, clearance, frontier = (a[keep] for a in data)
        if not len(xy):
            return None
        if self.stage == 1:
            separated = clearance >= .45
            if self.guards:
                old = np.asarray([in_map(('odom', *point), transform) for point in self.guards])
                separated &= cKDTree(old).query(xy)[0] >= camera_ranges(self.width)[0]
            if separated.any():
                ids = np.flatnonzero(separated)
                # Match route distance first, then use nearby boundary and frontier gain.
                shortlist = ids[np.argsort(travel[ids], kind='stable')[:32]]
                reachable_gain = self.gain(xy[shortlist], self.shadow_faces(), self.range, 16)
                rank = travel[shortlist] - .38*np.minimum(4, reachable_gain) - 9.*frontier[shortlist]
                i = shortlist[int(rank.argmin())]
                return self.goal(xy[i], travel[i], pose[2], 'sparse', gain=0)
            self.stage = 2
        eligible = (clearance >= .40)
        ids = np.flatnonzero(eligible)
        if not len(ids):
            return None
        shadow = self.shadow_faces()
        radius = self.range*(.65 if self.fallback else 1.)
        if len(shadow):
            optimum = self.cover(xy[ids], travel[ids], shadow, radius)
            if optimum is not None:
                index, views = optimum
                i = ids[index]
                delta = self.faces.xyz[views]-xy[i]
                width, yaw = closed_sector(np.arctan2(delta[:,1],delta[:,0]))
                return self.goal(xy[i], travel[i], yaw, 'shadow', len(views), width)
        ids = ids[frontier[ids] > 0]
        if not len(ids):
            return None
        if self.guards:
            old = np.asarray([in_map(('odom', *point), transform) for point in self.guards])
            ids = ids[cKDTree(old).query(xy[ids])[0] > .75]
        if not len(ids):
            return None
        i = ids[np.argmax(frontier[ids]/(travel[ids]/.28+4))]
        return self.goal(xy[i], travel[i], pose[2], 'frontier', 0)

    def possible(self, point, nearby, shadow):
        ids = shadow[np.asarray(nearby, dtype=int)]
        delta = point-self.faces.xyz[ids]
        signed = np.einsum('ij,ij->i', self.faces.normals[ids], delta)
        return ids[signed >= COS55*np.linalg.norm(delta, axis=1)]

    def gain(self, points, shadow, radius, limit):
        if not len(shadow):
            return np.zeros(len(points))
        neighbors = cKDTree(self.faces.xyz[shadow]).query_ball_point(points, radius)
        return np.asarray([len(self.visible_rays(point, self.possible(point, group, shadow)[:limit]))
                           for point, group in zip(points, neighbors)])

    def cover(self, points, distances, shadow, radius):
        neighbors = cKDTree(self.faces.xyz[shadow]).query_ball_point(points, radius)
        options = [self.possible(p, n, shadow) for p, n in zip(points, neighbors)]
        travel_time = distances/.28+4.
        upper = np.array([len(row) for row in options])/travel_time
        best, threshold = None, 0.
        for i in np.argsort(-upper, kind='stable'):
            if upper[i] <= threshold:
                break
            viewed = self.visible_rays(points[i], options[i])
            score = len(viewed)/travel_time[i]
            if score > threshold:
                best, threshold = (i, viewed), score
        return best

    @staticmethod
    def goal(point, distance, yaw, mode, gain, width=math.tau):
        return dict(x=float(point[0]), y=float(point[1]), yaw=float(yaw), distance=float(distance),
                    features=np.array([gain*.25, 0., distance, 0., 0.]), scan_angle=0.,
                    r32_kind='guard_'+mode, guard_mode=mode, guard_sector=width,
                    guard_gain=gain, stationary=False)
