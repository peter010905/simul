"""Champion fast-sector coverage planner (v17b): v14/v16e fast Stage1+Stage2 speed + gentle locality + consistent readable optics + planar-only on-demand rescue."""
from collections import deque
import math

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from osp_mission._r32_navigation_core import Grid, connected_nav_cells, nav_traversable
from osp_mission.adaptive_faces import indices
from osp_mission.grid_travel import travel_distances
from osp_mission.r32_drive import in_map
from osp_mission.wall_coverage_map import WallCoverageMap

# Planning incidence (45 deg) is strictly tighter than observed credit (47 deg) so every
# planned viewpoint is guaranteed to credit its target surface bins upon arrival, while
# keeping v14's full 3.0m (640p) / 3.5m (720p) fast exploration speed.
COS45 = math.cos(math.radians(45))
COS47 = math.cos(math.radians(47))
COS55 = math.cos(math.radians(55))
DEFAULT_HFOV = math.radians(64.2)
SCAN_OMEGA = .45
PLAN_MIN_DIST_M = 0.50
OBS_MIN_DIST_M = 0.42
GUARD_OVERHEAD_S = 6.0
LOCALITY_SCALE_M = 12.0
HARD_MIN_GUARD_SPACING_M = 0.45
SHADOW_MIN_GUARD_SPACING_M = 1.15
SHADOW_NEAR_GUARD_MIN_GAIN = 10.0
FALLBACK_MIN_GUARD_SPACING_M = 0.70
FRONTIER_MIN_GUARD_SPACING_M = 2.60
DISTINCT_VIEW_SEP_RAD = math.radians(30)


def camera_ranges(width):
    """(guard_spacing_m, readable_vis_range_m) tuned to camera horizontal resolution."""
    if width >= 1000:
        return 4.0, 3.5
    if width >= 500:
        return 3.4, 3.0
    return 2.8, 2.1


def convex_travel_time(distances_m, speed_mps=0.34):
    """Gentle convex travel cost: preserves fast 2-4m steps while penalizing 10-16m cross-room ping-pong."""
    d = np.asarray(distances_m, dtype=float)
    return (d / speed_mps) * (1.0 + d / LOCALITY_SCALE_M)


def estimated_turn_time(sector_width, current_yaw=0., target_yaw=0., hfov=DEFAULT_HFOV, omega=SCAN_OMEGA):
    """Estimate scan rotation time (s) for a viewpoint with given unseen sector."""
    if sector_width <= 1e-3:
        return 0.
    eff_hfov = .80 * hfov
    yaw_err = abs(math.remainder(target_yaw - current_yaw, math.tau))
    if sector_width <= eff_hfov:
        return (yaw_err / omega if yaw_err > .12 else 0.) + .3
    if sector_width <= math.radians(200):
        half = max(0., (sector_width - eff_hfov) / 2.) + .08
        e1 = abs(math.remainder(target_yaw - half - current_yaw, math.tau))
        e2 = abs(math.remainder(target_yaw + half - current_yaw, math.tau))
        return (min(e1, e2) + 2. * half) / omega + .5
    return math.tau / omega + .8


def coarse_grid(grid):
    factor = max(1, int(round(.25 / grid.resolution)))
    h, w = grid.cells.shape
    array = np.pad(grid.cells, ((0, -h % factor), (0, -w % factor)), constant_values=-1)
    blocks = array.reshape(array.shape[0] // factor, factor, -1, factor)
    blocked = (blocks > 25).any(axis=(1, 3))
    known = ((blocks >= 0) & (blocks <= 25)).sum(axis=(1, 3)) >= factor**2 / 2
    return Grid(np.where(blocked, 100, np.where(known, 0, -1)).astype(np.int8),
                factor * grid.resolution, grid.origin)


def closed_sector(angles):
    angles = np.sort(np.asarray(angles) % math.tau)
    gaps = np.diff(np.r_[angles, angles[0] + math.tau])
    k = int(gaps.argmax())
    width = math.tau - gaps[k]
    return float(width), float(math.remainder(angles[(k + 1) % len(angles)] + width / 2, math.tau))


def free_rays(grid, a, b):
    if not len(b):
        return np.array([], dtype=bool)
    vectors = b - a
    steps = max(2, math.ceil(np.linalg.norm(vectors, axis=1).max() / (.8 * grid.resolution)))
    fraction = np.linspace(0., 1., steps + 1)
    points = a + fraction[None, :, None] * vectors[:, None, :]
    r, c = indices(grid, points.reshape(-1, 2))
    inside = ((r >= 0) & (r < grid.cells.shape[0]) & (c >= 0) & (c < grid.cells.shape[1]))
    valid = np.zeros(len(r), bool)
    values = grid.cells[r[inside], c[inside]]
    valid[inside] = (values >= 0) & (values <= 25)
    return valid.reshape(len(b), -1).all(axis=1)


def connected_nav_near_start(costmap, pose, max_radius_m=0.24):
    """Like connected_nav_cells, but if robot center grazed inscribed cost (>=99) near a
    marker wall or chair/desk leg, flood-fill from the nearest traversable cell within 0.24 m.
    """
    nav = connected_nav_cells(costmap, pose)
    if nav.any():
        return nav
    start = costmap.index(*pose[:2])
    traversable = nav_traversable(costmap)
    if not costmap.inside(*start) or not traversable.any():
        return nav
    rad = max(1, int(math.ceil(max_radius_m / max(costmap.resolution, 1e-3))))
    r0, c0 = start
    r_lo, r_hi = max(0, r0 - rad), min(traversable.shape[0], r0 + rad + 1)
    c_lo, c_hi = max(0, c0 - rad), min(traversable.shape[1], c0 + rad + 1)
    sub = traversable[r_lo:r_hi, c_lo:c_hi]
    if not sub.any():
        return nav
    ys, xs = np.nonzero(sub)
    dists = (ys + r_lo - r0) ** 2 + (xs + c_lo - c0) ** 2
    best = int(np.argmin(dists))
    if math.sqrt(float(dists[best])) * costmap.resolution > max_radius_m + 1e-6:
        return nav
    nr, nc = int(ys[best] + r_lo), int(xs[best] + c_lo)
    components, _ = ndimage.label(traversable)
    return components == components[nr, nc]


def odom_xy(point, transform):
    x, y, yaw = transform
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * point[0] - s * point[1], y + s * point[0] + c * point[1])


class Discrete360GuardPlanner:
    def __init__(self):
        self.stage = 1
        self.fallback = False
        self.guards = []
        self.seen = set()
        self.seen_hits = {}
        self.near = set()
        self.attempted = set()
        self.view_angles = {}  # surface key -> list of distinct viewing bearings (>= 30 deg apart)
        self.scan_faces = None
        self.blocked = []
        self.width = 250
        self.hfov = DEFAULT_HFOV
        self.faces = WallCoverageMap()
        self.grid = None
        self.coarse = None
        self.cache = None
        self.frames_observed = 0
        self.redundant_frames = 0
        self.total_observed_bins = 0
        self.new_seen_bins = 0

    @property
    def range(self):
        return camera_ranges(self.width)[1]

    def current_coverage_ratio(self):
        keys = set(self.faces.keys)
        if not keys:
            return 0.
        return len(self.seen & keys) / len(keys)

    def metrics(self):
        keys = set(self.faces.keys)
        total = len(keys)
        seen_now = len(self.seen & keys) if total else 0
        two_view = sum(1 for k in keys if len(self.view_angles.get(k, ())) >= 2) if total else 0
        return dict(
            surface_coverage_ratio=round(seen_now / total, 4) if total else 0.,
            two_view_coverage_ratio=round(two_view / total, 4) if total else 0.,
            seen_bins=seen_now,
            total_surface_bins=total,
            frames_observed=self.frames_observed,
            redundant_frames=self.redundant_frames,
            redundant_observation_ratio=(
                round(self.redundant_frames / self.frames_observed, 4)
                if self.frames_observed else 0.
            ),
        )

    def update(self, raw, objects, now):
        if (self.cache is not None and now - self.cache < 2.
                and self.grid.cells.shape == raw.cells.shape and self.grid.origin == raw.origin):
            return
        self.cache = now
        if (self.faces.fitted_grid is not None and self.faces.fitted_grid.origin == raw.origin
                and np.array_equal(self.faces.fitted_grid.cells, raw.cells)):
            return
        self.grid = Grid(np.where(objects.virtual, 100, raw.cells), raw.resolution, raw.origin)
        self.coarse = coarse_grid(self.grid)
        free = (self.grid.cells >= 0) & (self.grid.cells <= 25)
        self.clearance = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * raw.resolution
        self.faces.update(raw, objects)
        self._supplement_small_surfaces(raw, objects, free)

    def _supplement_small_surfaces(self, raw, objects, free):
        """Append non-virtual small solid faces (>= 18 cells) dropped by 50-cm planar wall fitting."""
        if not hasattr(objects, 'surface') or not hasattr(objects, 'virtual'):
            return
        solid = objects.surface & ~objects.virtual
        labels_img, n_comp = ndimage.label(solid, np.ones((3, 3)))
        if n_comp == 0:
            return
        comp_sizes = np.bincount(labels_img.ravel())
        bulk_solid = (labels_img > 0) & (comp_sizes[labels_img] >= 18)
        boundary = bulk_solid & ndimage.binary_dilation(free)
        rows, cols = np.where(boundary)
        if len(rows) < 3:
            return
        cos, sin = math.cos(raw.origin[2]), math.sin(raw.origin[2])
        rot = np.array([[cos, sin], [-sin, cos]])
        xy = ((np.column_stack((cols, rows)) + .5) * raw.resolution) @ rot + raw.origin[:2]
        gx = ndimage.sobel(free.astype(float), axis=1)
        gy = ndimage.sobel(free.astype(float), axis=0)
        n_local = np.column_stack((gx[rows, cols], gy[rows, cols]))
        n_norm = np.linalg.norm(n_local, axis=1)
        good = n_norm > .1
        if not np.any(good):
            return
        rows, cols, xy = rows[good], cols[good], xy[good]
        normals = (n_local[good] / n_norm[good, None]) @ rot
        if len(self.faces.xyz):
            tree = cKDTree(self.faces.xyz)
            near_lists = tree.query_ball_point(xy, .30)
            missing = np.ones(len(xy), dtype=bool)
            for idx_pt, nbrs in enumerate(near_lists):
                if nbrs and float(np.max(self.faces.normals[nbrs] @ normals[idx_pt])) >= 0.65:
                    missing[idx_pt] = False
            if not np.any(missing):
                return
            rows, cols, xy, normals = rows[missing], cols[missing], xy[missing], normals[missing]
        owners_raw = -1 - labels_img[rows, cols]
        sector = np.rint(np.arctan2(normals[:, 1], normals[:, 0]) / (math.pi / 4)).astype(int) % 8
        bin_labels = np.column_stack((np.floor(xy / .25).astype(int), sector, owners_raw))
        bins, inv = np.unique(bin_labels, axis=0, return_inverse=True)
        counts = np.bincount(inv)
        new_xyz = np.column_stack([np.bincount(inv, weights=x) / counts for x in xy.T])
        vec = np.column_stack([np.bincount(inv, weights=n) for n in normals.T])
        vnorm = np.linalg.norm(vec, axis=1)
        keep = vnorm > 1e-6
        if not np.any(keep):
            return
        new_xyz = new_xyz[keep]
        new_normals = vec[keep] / vnorm[keep, None]
        new_keys = [tuple(row[:3]) for row in bins[keep]]
        new_owners = bins[keep, 3]
        if len(self.faces.xyz):
            self.faces.xyz = np.vstack((self.faces.xyz, new_xyz))
            self.faces.normals = np.vstack((self.faces.normals, new_normals))
            self.faces.keys = list(self.faces.keys) + new_keys
            self.faces.owners = np.concatenate((self.faces.owners, new_owners))
        else:
            self.faces.xyz = new_xyz
            self.faces.normals = new_normals
            self.faces.keys = new_keys
            self.faces.owners = new_owners
        self.faces.neighbors = cKDTree(self.faces.xyz).query_ball_point(self.faces.xyz, .37)

    def _record_view_angle(self, key, angle):
        angles = self.view_angles.setdefault(key, [])
        if all(abs(math.remainder(angle - prev, math.tau)) >= DISTINCT_VIEW_SEP_RAD for prev in angles):
            if len(angles) < 4:
                angles.append(float(angle))

    def observed(self, pose, hfov, omega, fps):
        self.hfov = float(hfov) if math.isfinite(hfov) and 0.2 < hfov < math.pi else self.hfov
        max_omega = .25 if fps <= 6.5 else .50
        if (self.grid is None or not len(self.faces.xyz) or not math.isfinite(omega)
                or abs(omega) > max_omega):
            return
        xy = np.array(pose[:2])
        delta = self.faces.xyz - xy
        radius = np.linalg.norm(delta, axis=1)
        bearing = np.arctan2(delta[:, 1], delta[:, 0])
        pointing = np.abs(np.remainder(bearing - pose[2] + math.pi, math.tau) - math.pi)
        dot = -np.einsum('ij,ij->i', delta, self.faces.normals)
        # Consistent readable optics (slightly looser than planning COS45 / self.range)
        # while rejecting too-close (<0.42m), grazing (>47 deg), and 1-frame blurry glitches.
        obs_max_r = self.range + 0.15
        ids = np.flatnonzero((radius <= obs_max_r) & (radius >= OBS_MIN_DIST_M) &
                             (pointing <= .85 * hfov / 2.) & (dot >= COS47 * radius))
        visible = self.visible_rays(xy, ids)
        self.frames_observed += 1
        need_hits = 1 if fps <= 6.5 else 2
        new_in_frame = 0
        for k in visible:
            key = self.faces.keys[k]
            hits = self.seen_hits.get(key, 0) + 1
            self.seen_hits[key] = hits
            if hits < need_hits:
                continue
            if self.scan_faces is not None:
                self.scan_faces.add(key)
            if key not in self.seen:
                new_in_frame += 1
            self.seen.add(key)
            view_dir = math.atan2(xy[1] - self.faces.xyz[k, 1], xy[0] - self.faces.xyz[k, 0])
            self._record_view_angle(key, view_dir)
            if radius[k] <= .70 * self.range:
                self.near.add(key)
        self.total_observed_bins += len(visible)
        self.new_seen_bins += new_in_frame
        if len(visible) > 0 and new_in_frame == 0:
            self.redundant_frames += 1

    def visible_rays(self, xy, ids):
        if not len(ids):
            return np.array([], dtype=int)
        end = self.faces.xyz[ids] + self.faces.normals[ids] * max(.09, 1.5 * self.grid.resolution)
        return ids[free_rays(self.grid, xy, end)]

    def unseen_sector(self, pose, radius=None):
        """Compute live unseen surface sector (width, center_yaw, count) from pose.

        Also opportunistically includes nearby (<= 2.0 m) single-view PLANAR surfaces (owner >= 0)
        from a genuinely novel parallax angle (>= 30 deg) to clear chair-leg occlusions in-place
        without wasting spin time on non-planar chair legs.
        """
        if self.grid is None or not len(self.faces.xyz):
            return math.tau, float(pose[2]), 0
        xy = np.asarray(pose[:2], dtype=float)
        rad = float(radius) if radius is not None else self.range * (.85 if self.fallback else 1.)
        visible_list = []

        shadow = self.shadow_faces()
        if len(shadow):
            delta_all = self.faces.xyz[shadow] - xy
            dist = np.linalg.norm(delta_all, axis=1)
            near_idx = np.flatnonzero((dist <= rad + 0.10) & (dist >= OBS_MIN_DIST_M))
            if len(near_idx):
                facing = self.possible(xy, near_idx, shadow, min_dist=OBS_MIN_DIST_M)
                if len(facing):
                    vis = self.visible_rays(xy, facing)
                    if self.fallback and len(vis):
                        vis = self._filter_novel_angle(xy, vis)
                    if len(vis):
                        visible_list.append(vis)

        if not self.fallback:
            owners = getattr(self.faces, 'owners', None)
            all_ids = np.arange(len(self.faces.xyz), dtype=int)
            delta_c = self.faces.xyz - xy
            dist_c = np.linalg.norm(delta_c, axis=1)
            close_mask = (dist_c <= min(2.0, rad)) & (dist_c >= OBS_MIN_DIST_M)
            if owners is not None and len(owners) == len(self.faces.xyz):
                close_mask &= (owners >= 0)
            close_idx = np.flatnonzero(close_mask)
            if len(close_idx):
                need_2v = np.asarray(
                    [i for i in close_idx if len(self.view_angles.get(self.faces.keys[i], ())) < 2],
                    dtype=int,
                )
                if len(need_2v):
                    facing_c = self.possible(xy, need_2v, all_ids, min_dist=OBS_MIN_DIST_M)
                    if len(facing_c):
                        vis_c = self.visible_rays(xy, facing_c)
                        vis_c = self._filter_novel_angle(xy, vis_c)
                        if len(vis_c):
                            visible_list.append(vis_c)

        if not visible_list:
            return 0., float(pose[2]), 0
        visible = np.unique(np.concatenate(visible_list))
        delta = self.faces.xyz[visible] - xy
        width, center_yaw = closed_sector(np.arctan2(delta[:, 1], delta[:, 0]))
        if 0. < width < math.radians(180):
            width = min(math.tau, width + .25)
        return width, center_yaw, len(visible)

    def _filter_novel_angle(self, xy, ids):
        """During 2-view occlusion rescue, keep bins viewed from a genuinely new angle (>=30 deg)."""
        kept = []
        for k in ids:
            key = self.faces.keys[k]
            prevs = self.view_angles.get(key)
            if not prevs:
                kept.append(k)
                continue
            ang = math.atan2(xy[1] - self.faces.xyz[k, 1], xy[0] - self.faces.xyz[k, 0])
            if all(abs(math.remainder(ang - p, math.tau)) >= DISTINCT_VIEW_SEP_RAD for p in prevs):
                kept.append(k)
        return np.asarray(kept, dtype=int)

    def begin_scan(self):
        self.scan_faces = set()

    def end_scan(self, scanned, guard_odom, record_guard):
        if scanned and self.scan_faces is not None:
            self.attempted.update(self.scan_faces)
            if record_guard and guard_odom is not None:
                self.guards.append(guard_odom)
        self.scan_faces = None

    def reject(self, point_odom, elapsed):
        self.blocked.append((tuple(point_odom), elapsed + 75.))

    def shadow_faces(self):
        owners = getattr(self.faces, 'owners', None)
        if self.fallback:
            # 2-viewpoint rescue: target ONLY truly unseen bins OR planar surfaces (owner >= 0)
            # lacking close 2-angle coverage (never waste fallback re-scanning chair-leg clumps).
            observed = {
                k for k in self.near
                if len(self.view_angles.get(k, ())) >= 2
            }
            remaining = {
                i for i, key in enumerate(self.faces.keys)
                if (key not in self.seen) or (
                    key not in observed and (owners is None or int(owners[i]) >= 0)
                )
            }
        else:
            observed = self.seen | self.attempted
            remaining = {i for i, key in enumerate(self.faces.keys) if key not in observed}
        valid = []
        while remaining:
            group = [remaining.pop()]
            queue = deque(group)
            while queue:
                i = queue.popleft()
                for j in self.faces.neighbors[i]:
                    if (j in remaining and self.faces.owners[j] == self.faces.owners[i] and
                            self.faces.normals[i] @ self.faces.normals[j] >= COS55):
                        remaining.remove(j)
                        group.append(j)
                        queue.append(j)
            if len(group) >= 2:
                normal = self.faces.normals[group].mean(axis=0)
                tangent = np.array([-normal[1], normal[0]]) / np.linalg.norm(normal)
                if np.ptp(self.faces.xyz[group] @ tangent) >= .15 - 1e-8:
                    valid.extend(group)
        return np.asarray(sorted(valid), dtype=int)

    def candidates(self, cost, pose, elapsed, transform):
        grid = self.coarse
        free = grid.cells == 0
        start = grid.index(*pose[:2])
        if not grid.inside(*start):
            return None
        allowed = free.copy()
        allowed[start] = True
        length = travel_distances(allowed, *start, grid.resolution)
        rows, cols = np.where(free & np.isfinite(length))
        if not len(rows):
            return None
        cos, sin = math.cos(grid.origin[2]), math.sin(grid.origin[2])
        points = ((np.column_stack((cols, rows)) + .5) * grid.resolution
                  @ np.array([[cos, sin], [-sin, cos]]) + grid.origin[:2])
        r, c = indices(self.grid, points)
        u, v = indices(cost, points)
        nav = connected_nav_near_start(cost, pose)
        good = ((u >= 0) & (v >= 0) & (u < nav.shape[0]) & (v < nav.shape[1]))
        good &= ((r >= 0) & (c >= 0) & (r < self.grid.cells.shape[0]) & (c < self.grid.cells.shape[1]))
        ids = np.flatnonzero(good)
        ids = ids[nav[u[ids], v[ids]] & (cost.cells[u[ids], v[ids]] == 0)]
        self.blocked = [(p, until) for p, until in self.blocked if elapsed < until]
        for point, _ in self.blocked:
            center = in_map(('odom', *point), transform)
            ids = ids[np.linalg.norm(points[ids] - center, axis=1) >= 1.15]
        # Only treat contiguous (>= 0.5m x 0.5m) unmapped regions as exploration frontiers.
        unknown_bulk = ndimage.binary_opening(grid.cells < 0, structure=np.ones((2, 2)))
        frontier = ndimage.binary_dilation(unknown_bulk) & free
        frontier_gain = ndimage.uniform_filter(frontier.astype(float), size=9)
        return (points[ids], length[rows[ids], cols[ids]], self.clearance[r[ids], c[ids]],
                frontier_gain[rows[ids], cols[ids]])

    def choose(self, cost, pose, transform, elapsed, remaining):
        if self.grid is None:
            return None
        if elapsed >= 120.:
            self.stage = 2
        data = self.candidates(cost, pose, elapsed, transform)
        if data is None:
            return None
        xy, travel, clearance, frontier = data
        keep = (travel >= .25) & (travel / .34 + 4. <= remaining)
        xy, travel, clearance, frontier = (a[keep] for a in data)
        if not len(xy):
            return None
        shadow = self.shadow_faces()
        old_guards = (
            np.asarray([in_map(('odom', *point), transform) for point in self.guards])
            if self.guards else None
        )
        # Stage 1: fast open-hub overview (v14/v16e speed engine, now with gentle locality)
        if self.stage == 1:
            separated = clearance >= .45
            if old_guards is not None:
                separated &= cKDTree(old_guards).query(xy)[0] >= camera_ranges(self.width)[0]
            if separated.any():
                ids = np.flatnonzero(separated)
                by_dist = ids[np.argsort(travel[ids], kind='stable')[:32]]
                by_front = ids[np.argsort(-frontier[ids], kind='stable')[:24]]
                shortlist = np.unique(np.concatenate((by_dist, by_front)))
                bin_weights = self._bin_weights()
                best = None
                for idx in shortlist:
                    pt = xy[idx]
                    viewed = self._visible_shadow_from(pt, shadow, self.range)
                    g = len(viewed)
                    wg = float(bin_weights[viewed].sum()) if g > 0 else 0.0
                    if wg < 4.0 and float(frontier[idx]) < 0.05:
                        continue
                    if g > 0:
                        delta = self.faces.xyz[viewed] - pt
                        width, yaw = closed_sector(np.arctan2(delta[:, 1], delta[:, 0]))
                    else:
                        width, yaw = math.tau, float(pose[2])
                    t_cost = float(convex_travel_time(travel[idx])) + estimated_turn_time(width, yaw, yaw, self.hfov) + 2.5
                    value = wg + 220. * float(frontier[idx]) + 1.0
                    score = value / t_cost
                    if best is None or score > best[0]:
                        best = (score, idx, yaw, g, width)
                if best is not None:
                    _, i, yaw, g, width = best
                    return self.goal(xy[i], travel[i], yaw, 'sparse', gain=g, width=width)
            self.stage = 2

        eligible = (clearance >= .36 if self.fallback else clearance >= .40)
        ids = np.flatnonzero(eligible)
        if not len(ids):
            return None
        guard_dists = cKDTree(old_guards).query(xy[ids])[0] if old_guards is not None else None
        radius = self.range * (.85 if self.fallback else 1.)

        best_shadow = None
        if len(shadow):
            optimum = self.cover(xy[ids], travel[ids], shadow, radius, guard_dists=guard_dists)
            if optimum is not None:
                index, views, width, yaw, score = optimum
                best_shadow = (score, ids[index], views, width, yaw)

        best_frontier = None
        f_mask = frontier[ids] >= 0.03
        if guard_dists is not None:
            f_mask &= guard_dists >= FRONTIER_MIN_GUARD_SPACING_M
        f_local = np.flatnonzero(f_mask)
        if len(f_local):
            f_tcost = convex_travel_time(travel[ids[f_local]]) + GUARD_OVERHEAD_S
            f_scores = (300.0 * frontier[ids[f_local]]) / f_tcost
            k = int(np.argmax(f_scores))
            fi = ids[f_local[k]]
            best_frontier = (float(f_scores[k]), fi)

        if best_frontier is not None and (best_shadow is None or best_frontier[0] > best_shadow[0]):
            fi = best_frontier[1]
            return self.goal(xy[fi], travel[fi], pose[2], 'frontier', 0, width=math.tau)
        if best_shadow is not None:
            _, i, views, width, yaw = best_shadow
            return self.goal(xy[i], travel[i], yaw, 'shadow', len(views), width)

        f_any = np.flatnonzero(frontier[ids] > 0)
        if len(f_any):
            if guard_dists is not None:
                f_any = f_any[guard_dists[f_any] > .75]
            if len(f_any):
                f_tcost = convex_travel_time(travel[ids[f_any]]) + 4.0
                k = int(np.argmax(frontier[ids[f_any]] / f_tcost))
                fi = ids[f_any[k]]
                return self.goal(xy[fi], travel[fi], pose[2], 'frontier', 0, width=math.tau)
        return None

    def _visible_shadow_from(self, point, shadow, radius):
        if not len(shadow):
            return np.array([], dtype=int)
        delta = self.faces.xyz[shadow] - point
        dist = np.linalg.norm(delta, axis=1)
        near_idx = np.flatnonzero((dist <= radius) & (dist >= PLAN_MIN_DIST_M))
        if not len(near_idx):
            return np.array([], dtype=int)
        facing = self.possible(point, near_idx, shadow)
        if not len(facing):
            return np.array([], dtype=int)
        return self.visible_rays(point, facing)

    def possible(self, point, nearby, shadow, min_dist=PLAN_MIN_DIST_M):
        ids = shadow[np.asarray(nearby, dtype=int)]
        delta = point - self.faces.xyz[ids]
        dist = np.linalg.norm(delta, axis=1)
        signed = np.einsum('ij,ij->i', self.faces.normals[ids], delta)
        return ids[(dist >= min_dist) & (signed >= COS45 * dist)]

    def gain(self, points, shadow, radius, limit):
        if not len(shadow):
            return np.zeros(len(points))
        neighbors = cKDTree(self.faces.xyz[shadow]).query_ball_point(points, radius)
        return np.asarray([len(self.visible_rays(point, self.possible(point, group, shadow)[:limit]))
                           for point, group in zip(points, neighbors)])

    def _bin_weights(self):
        """Prioritize freestanding planar boxes without false positives on chair walls/legs.

        - Non-planar clumps (owner < 0: chair legs, desk legs, clutter): ALWAYS 1.0x.
        - Multi-face planar box (owner >= 0, 4..28 bins, normals >= 70 deg apart): 3.5x.
        - Compact single-face planar segment (owner >= 0, 3..14 bins, <= 1.2 m span): 2.0x.
        - Long perimeter walls (> 28 bins or > 1.2 m 1-sided wall): 1.0x.
        """
        n = len(self.faces.keys)
        if n == 0:
            return np.zeros(0, dtype=float)
        owners = getattr(self.faces, 'owners', None)
        normals = getattr(self.faces, 'normals', None)
        xyz = getattr(self.faces, 'xyz', None)
        weights = np.ones(n, dtype=float)
        if owners is not None and len(owners) == n:
            by_owner = {}
            for k, ow in enumerate(owners):
                ow_i = int(ow)
                if ow_i >= 0:
                    by_owner.setdefault(ow_i, []).append(k)
            owner_weight = {}
            for ow_i, idxs in by_owner.items():
                cnt = len(idxs)
                if not (3 <= cnt <= 28):
                    continue
                if normals is not None and len(normals) == n:
                    ns = np.asarray(normals[idxs], dtype=float)
                    min_dot = float((ns @ ns.T).min())
                    if cnt >= 4 and min_dot <= 0.342:  # >= 70 deg multi-face planar box
                        owner_weight[ow_i] = 3.5
                    elif cnt <= 14 and xyz is not None and len(xyz) == n:
                        if float(np.max(np.ptp(np.asarray(xyz[idxs], dtype=float), axis=0))) <= 1.2:
                            owner_weight[ow_i] = 2.0
                elif cnt >= 4:
                    owner_weight[ow_i] = 3.5
            for k in range(n):
                w = owner_weight.get(int(owners[k]))
                if w is not None:
                    weights[k] = w
        if self.fallback:
            for k, key in enumerate(self.faces.keys):
                if key not in self.seen:
                    weights[k] *= 10.0
        return weights

    def cover(self, points, distances, shadow, radius, *, guard_dists=None):
        neighbors = cKDTree(self.faces.xyz[shadow]).query_ball_point(points, radius)
        options = [self.possible(p, n, shadow) for p, n in zip(points, neighbors)]
        travel_cost = convex_travel_time(distances)
        min_time = travel_cost + GUARD_OVERHEAD_S
        bin_weights = self._bin_weights()
        upper = np.array([float(bin_weights[row].sum()) if len(row) else 0.0 for row in options]) / min_time
        best, threshold = None, 0.
        for i in np.argsort(-upper, kind='stable'):
            if upper[i] <= threshold:
                break
            if not len(options[i]):
                continue
            if guard_dists is not None and guard_dists[i] < HARD_MIN_GUARD_SPACING_M:
                continue
            if self.fallback and guard_dists is not None and guard_dists[i] < FALLBACK_MIN_GUARD_SPACING_M:
                continue
            viewed = self.visible_rays(points[i], options[i])
            if self.fallback and len(viewed):
                viewed = self._filter_novel_angle(points[i], viewed)
            if not len(viewed):
                continue
            weighted = float(bin_weights[viewed].sum())
            if (not self.fallback and guard_dists is not None
                    and guard_dists[i] < SHADOW_MIN_GUARD_SPACING_M
                    and weighted < SHADOW_NEAR_GUARD_MIN_GAIN):
                continue
            delta = self.faces.xyz[viewed] - points[i]
            width, yaw = closed_sector(np.arctan2(delta[:, 1], delta[:, 0]))
            turn_s = estimated_turn_time(width, yaw, yaw, self.hfov)
            score = weighted / (float(travel_cost[i]) + turn_s + GUARD_OVERHEAD_S)
            if score > threshold:
                best, threshold = (i, viewed, width, yaw, score), score
        return best

    @staticmethod
    def goal(point, distance, yaw, mode, gain, width=math.tau):
        return dict(x=float(point[0]), y=float(point[1]), yaw=float(yaw), distance=float(distance),
                    features=np.array([gain * .25, 0., distance, 0., 0.]), scan_angle=0.,
                    r32_kind='guard_' + mode, guard_mode=mode, guard_sector=float(width),
                    guard_gain=int(gain), stationary=False)
