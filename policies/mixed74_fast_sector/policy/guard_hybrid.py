"""Adapt the fast-sector guard planner to the existing marker and mission interfaces."""
import json
import math
from pathlib import Path

import numpy as np
from rclpy.time import Time

from osp_mission._r32_navigation_core import connected_nav_cells
from osp_mission.discrete360 import Discrete360GuardPlanner, connected_nav_near_start, odom_xy
from osp_mission.hybrid import Hybrid
from osp_mission.marker_approach import search_open
from osp_mission.phased_hybrid import PhasedHybrid
from osp_mission.r32_drive import grid_from_message


class GuardHybrid(PhasedHybrid):
    def __init__(self):
        super().__init__()
        self.guard = Discrete360GuardPlanner()
        # Keep the existing book-keeping interface for inherited marker/contact
        # callbacks. None of its exploration proposals are used by this adapter.
        self.schedule.wall_lap.phase = 'interior'
        self.band_rejected_selected = True
        self.active_print_priority = False
        self.strong_pending_until = 0.

    def select(self, owner, selected, data, viewed, pose, transform, *,
               print_only=False, box_probe=False, choices=()):
        marker = selected if selected and ('approach_id' in selected or 'focus_id' in selected) else None
        msg = self.drive.costmap
        now = owner.now()
        clock = owner.clock_seconds()
        remaining = owner.p('duration')-(now-owner.started)
        if msg is None or transform is None or self.guard.grid is None or msg.header.frame_id != owner.p('map_frame'):
            return marker
        if not -.1 <= clock-Time.from_msg(msg.header.stamp).nanoseconds/1e9 <= 3.:
            return marker
        grid, cost = self.guard.grid, grid_from_message(msg)

        def veto(goal):
            flow = owner.navigation_flow
            return ((owner.live_objects is not None and owner.live_objects.chair((goal['x'], goal['y']), .36))
                    or (flow is not None and flow.blocked(goal, transform, now)))

        search = search_open(owner.approach, owner.targets)
        elapsed = now - owner.started
        cov = self.guard.current_coverage_ratio()
        need_more = len(owner.targets) < owner.approach.expected_marker_count
        self.guard.fallback = False  # On-demand only when reachable unseen surfaces are exhausted
        bearing = self.schedule.bearing_advance
        # Enable ray-to-surface archive approach once startup scan finishes so any
        # coherently decoded long-range marker (no_range) gets a close 1.15m look
        # while the robot is still within range.
        bearing.fallback = self.guard.fallback or (elapsed >= 30. and need_more)
        if marker or owner.targets or (search and (bearing.supported or (bearing.fallback and bearing.archive))):
            safe, distances = grid.reachable(pose[:2], .38)
            nav = connected_nav_near_start(cost, pose)
            measured = self.registered_view(owner, grid, cost, safe, distances, nav, pose, remaining, veto)
            if measured is not None:
                return measured
            if marker is not None:
                return marker
            if search:
                relook = bearing.choose(grid, cost, safe, nav, distances, pose, transform, owner.targets,
                                        clock, remaining, veto, owner.approach.expected_marker_count)
                if relook is not None:
                    return relook
        if search and not print_only:
            cue = self.memory.choose(grid, cost, pose, transform, owner.targets, clock, veto)
            if cue is not None:
                return cue
        if print_only:
            return None
        goal = self.guard.choose(cost, pose, transform, elapsed, remaining)
        if need_more and not self.guard.fallback and goal is None:
            self.guard.fallback = True
            goal = self.guard.choose(cost, pose, transform, elapsed, remaining)
        if goal is not None:
            goal['guard_odom'] = odom_xy((goal['x'], goal['y']), transform)
        elif getattr(owner, 'guard_runtime', None) is not None:
            owner.guard_runtime.note_no_plan(odom_xy(pose[:2], transform))
        return goal

    @staticmethod
    def registered_view(owner, grid, cost, safe, distances, nav, pose, remaining, veto):
        approach = owner.approach
        clock = owner.clock_seconds()
        candidates = []
        for ident, point in owner.targets.items():
            if (ident not in approach.confirmed_ids or approach.verified(ident)
                    or clock-approach.last_attempt.get(ident, -math.inf) < 15.):
                continue
            target = np.asarray(point)
            hint = approach.hints.get(ident)
            if hint is None or math.dist(target, hint['point']) > .25:
                continue
            direction = hint['observer']-target
            if not np.isfinite(direction).all() or np.linalg.norm(direction) < .30:
                continue
            for offset, p in approach.near_views(target, direction, (1.15, 1.05, 1.25)):
                tried = approach.routed_views.get(ident, ())
                if len(tried) >= 2 or offset in tried:
                    continue
                cell, nc = grid.index(*p), cost.index(*p)
                if (not grid.inside(*cell) or not cost.inside(*nc) or not safe[cell] or not nav[nc]
                        or not .25 <= distances[cell] <= .22*(min(remaining, 65.)-8.)):
                    continue
                if not grid.line_clear(p, target + .25*(p-target)/np.linalg.norm(p-target)):
                    continue
                walk = float(distances[cell])
                yaw = math.atan2(target[1]-p[1], target[0]-p[0])
                goal = dict(x=float(p[0]), y=float(p[1]), yaw=yaw, approach_id=ident,
                            routed_offset=offset, routed_approach_m=walk, face_inspection=True,
                            scan_angle=0., stationary=False, distance=walk,
                            features=np.array([0., 0., walk, 0., 0.]))
                if not veto(goal):
                    candidates.append((walk + abs(offset) + 3.*abs(math.dist(p, target)-1.15), goal))
        if candidates:
            return min(candidates, key=lambda row: row[0])[1]
        return approach.routed_approach(grid, cost, safe, nav, distances, pose,
                                        owner.targets, clock, remaining, veto)

    def should_interrupt(self, owner):
        return False

    def dispatched(self, owner, goal):
        Hybrid.dispatched(self, owner, goal)
        self.active_print_priority = any(key in goal for key in
                                         ('approach_id', 'focus_id', 'bearing_advance_id', 'print_point'))
        self.schedule.bearing_advance.dispatched(goal)
        self.strong_pending_until = 0.
        point = getattr(owner, 'guard_odom', None)
        if point is not None:
            owner.guard_runtime.dispatch(goal, point)
        metrics = owner.guard_runtime.metrics() if getattr(owner, 'guard_runtime', None) is not None else self.guard.metrics()
        row = dict(
            elapsed=owner.now()-owner.started,
            stage=self.guard.stage,
            mode=goal.get('guard_mode'),
            gain=goal.get('guard_gain'),
            sector_deg=round(math.degrees(goal.get('guard_sector', math.tau)), 1),
            seen=len(self.guard.seen),
            close=len(self.guard.near),
            guards=len(self.guard.guards),
            surface_count=len(self.guard.faces.keys),
            point=[goal['x'], goal['y'], goal['yaw']],
            bearing_id=goal.get('bearing_advance_id'),
            **metrics,
        )
        try:
            with (Path(owner.p('output_dir'))/'discrete360.jsonl').open('a') as stream:
                stream.write(json.dumps(row)+'\n')
        except OSError as exc:
            owner.get_logger().debug(str(exc))
