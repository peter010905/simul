#!/usr/bin/env python3
"""Unit tests for the .74s Fast Sector Scan physical policy."""
import math
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

# Guard geometry & sweep tests run in pure Python without ROS/numpy if numpy is stubbed;
# inside osp-jazzy (with numpy/scipy), all planner tests also run.
try:
    import numpy as np  # noqa: F401
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False


class TestPlanSectorTurns(unittest.TestCase):
    def setUp(self):
        if not HAS_NUMPY:
            # Allow importing pure-math parts of guard_geometry on macOS without numpy
            import types
            sys.modules.setdefault('numpy', types.ModuleType('numpy'))
        import guard_geometry
        self.gg = guard_geometry

    def test_startup_always_full_360_continuous_at_10fps(self):
        kind, turns, hold, need = self.gg.plan_sector_turns(
            math.radians(30), math.radians(64.2), fps=10.0, startup=True
        )
        self.assertEqual(kind, 'full')
        self.assertEqual(turns, [math.pi, math.pi])  # 2x180 continuous instead of 6x60!
        self.assertAlmostEqual(hold, 0.12)
        self.assertEqual(need, 1)

    def test_zero_unseen_skips_rotation(self):
        kind, turns, hold, need = self.gg.plan_sector_turns(0.0, math.radians(64.2), fps=10.0, startup=False)
        self.assertEqual(kind, 'skip')
        self.assertEqual(turns, [])
        self.assertEqual(hold, 0.0)
        self.assertEqual(need, 0)

    def test_single_fov_sector_no_unnecessary_spin(self):
        kind, turns, hold, need = self.gg.plan_sector_turns(
            math.radians(50), math.radians(64.2), yaw_error=0.05, fps=10.0, startup=False
        )
        self.assertEqual(kind, 'single')
        self.assertEqual(turns, [])

        # If facing away by 90 deg, aligns once without doing 360
        kind2, turns2, _, _ = self.gg.plan_sector_turns(
            math.radians(50), math.radians(64.2), yaw_error=math.pi / 2, fps=10.0, startup=False
        )
        self.assertEqual(kind2, 'single')
        self.assertEqual(len(turns2), 1)
        self.assertAlmostEqual(turns2[0], math.pi / 2, places=3)

    def test_partial_sector_60_to_180_minimal_sweep(self):
        hfov = math.radians(64.2)
        # 140 deg unseen sector centered ahead -> ~42.6 deg to edge + ~85.2 deg sweep (total ~128 deg << 360 deg!)
        kind, turns, hold, need = self.gg.plan_sector_turns(
            math.radians(140), hfov, yaw_error=0.0, fps=10.0, startup=False
        )
        self.assertEqual(kind, 'sector')
        self.assertEqual(len(turns), 2)
        total_deg = math.degrees(sum(abs(t) for t in turns))
        self.assertLess(total_deg, 150.0)
        self.assertGreater(total_deg, 100.0)

        # Off-center sector: robot already near left edge -> picks nearer edge first!
        kind2, turns2, _, _ = self.gg.plan_sector_turns(
            math.radians(140), hfov, yaw_error=math.radians(-40), fps=10.0, startup=False
        )
        self.assertEqual(kind2, 'sector')
        self.assertLess(math.degrees(sum(abs(t) for t in turns2)), 115.0)

    def test_sweep_metrics_tracking(self):
        sw = self.gg.ScanSweep()
        hfov = math.radians(64.2)
        # 1 startup full 360 + 2 partial + 1 skipped -> targeted_scan_ratio = 3/4 = 0.75
        sw.begin(0.0, 10.0, False, math.tau, hfov, startup=True)
        sw.begin(20.0, 10.0, True, math.radians(120), hfov, yaw_error=0.0, startup=False)
        sw.begin(30.0, 10.0, True, math.radians(40), hfov, yaw_error=0.0, startup=False)
        sw.begin(40.0, 10.0, True, 0.0, hfov, yaw_error=0.0, startup=False)
        m = sw.metrics()
        self.assertEqual(m['full_360_scans'], 1)
        self.assertEqual(m['partial_scans'], 2)
        self.assertEqual(m['skipped_scans'], 1)
        self.assertAlmostEqual(m['targeted_scan_ratio'], 0.75)

        # Verify skipped sweep finishes immediately without waiting for frames
        action, angle = sw.step(40.0)
        self.assertEqual((action, angle), ('finish', 0.0))




class TestConfirmedCloseRangeReanchor(unittest.TestCase):
    def setUp(self):
        if not HAS_NUMPY:
            self.skipTest("numpy required")
        import landmark_reacquisition
        self.ObservationConsensus = landmark_reacquisition.ObservationConsensus

    def test_confirmed_drifted_landmark_reanchors_on_tight_close_range_consensus(self):
        guard = self.ObservationConsensus()
        history = [(t, np.array([-49.97, 2.33, 0.45])) for t in (0, 200_000_000, 400_000_000)]
        # 0.90 m SLAM drift; 3 close-range frames accumulate, 4th triggers re-anchor.
        drifted = [
            (10_000_000_000, [-49.10, 2.10, 0.44], 44.0),
            (10_200_000_000, [-49.08, 2.11, 0.45], 46.0),
            (10_400_000_000, [-49.11, 2.09, 0.45], 48.0),
        ]
        for stamp, pt, px in drifted:
            self.assertEqual(guard.update(0, history, stamp, pt, px, close_range=True), "inconsistent")
            self.assertEqual(len(history), 3)
        # Transient distant frame in between must not wipe pending close-range cluster.
        self.assertEqual(
            guard.update(0, history, 10_500_000_000, [-49.10, 2.10, 0.45], 45.0, close_range=False),
            "inconsistent",
        )
        verdict = guard.update(0, history, 10_600_000_000, [-49.09, 2.10, 0.45], 47.0, close_range=True)
        self.assertEqual(verdict, "recovered")
        self.assertEqual(len(history), 4)
        self.assertEqual(guard.last_recovery["reason"], "confirmed_close_reanchor")
        self.assertGreater(guard.last_recovery["shift_m"], 0.85)
        # Subsequent close-range readings are now accepted directly.
        self.assertEqual(
            guard.update(0, history, 10_800_000_000, [-49.10, 2.10, 0.45], 48.0, close_range=True),
            "accepted",
        )
        self.assertEqual(len(history), 5)

    def test_confirmed_landmark_never_reanchors_when_distant_too_far_too_small_or_scattered(self):
        guard = self.ObservationConsensus()
        # Distant (close_range=False) never moves confirmed anchor
        h1 = [(t, np.array([0.0, 0.0, 0.45])) for t in (0, 200_000_000, 400_000_000)]
        for t in (1_000_000_000, 1_200_000_000, 1_400_000_000, 1_600_000_000):
            self.assertEqual(guard.update(7, h1, t, [0.9, 0.0, 0.45], 45.0, close_range=False), "inconsistent")
        self.assertTrue(np.allclose(h1[0][1], [0.0, 0.0, 0.45]))

        # Huge cross-room jump (> 3.0 m) rejected even at close_range=True
        h2 = [(t, np.array([0.0, 0.0, 0.45])) for t in (0, 200_000_000, 400_000_000)]
        for t in (1_000_000_000, 1_200_000_000, 1_400_000_000, 1_600_000_000):
            self.assertEqual(guard.update(8, h2, t, [3.5, 0.0, 0.45], 50.0, close_range=True), "inconsistent")
        self.assertTrue(np.allclose(h2[0][1], [0.0, 0.0, 0.45]))

        # Small marker (< 22 px) rejected for confirmed re-anchor
        h3 = [(t, np.array([0.0, 0.0, 0.45])) for t in (0, 200_000_000, 400_000_000)]
        for t in (1_000_000_000, 1_200_000_000, 1_400_000_000, 1_600_000_000):
            self.assertEqual(guard.update(9, h3, t, [0.9, 0.0, 0.45], 20.0, close_range=True), "inconsistent")
        self.assertTrue(np.allclose(h3[0][1], [0.0, 0.0, 0.45]))

        # Scattered spread (> 0.20 m) rejected
        h4 = [(t, np.array([0.0, 0.0, 0.45])) for t in (0, 200_000_000, 400_000_000)]
        pts = ([0.9, 0.0, 0.45], [1.2, 0.0, 0.45], [0.9, 0.0, 0.45], [1.2, 0.0, 0.45])
        for i, pt in enumerate(pts):
            self.assertEqual(
                guard.update(10, h4, 1_000_000_000 + i * 200_000_000, pt, 45.0, close_range=True),
                "inconsistent",
            )
        self.assertTrue(np.allclose(h4[0][1], [0.0, 0.0, 0.45]))




class TestV15BoxWeightFilter(unittest.TestCase):
    def setUp(self):
        if not HAS_NUMPY:
            self.skipTest("numpy required")
        import types
        import discrete360
        self.planner = discrete360.Discrete360GuardPlanner()

    def test_planar_multiface_box_boosted_while_chair_wall_and_dots_stay_1x(self):
        # Owner 1: true planar box (6 bins, +X and +Y faces -> 90 deg apart) => 3.5x
        # Owner 2: 1-sided protruding chair-wall (6 bins, all facing +X) => 1.0x
        # Owner -3: non-planar supplemental chair clump (6 bins, 90 deg apart) => 1.0x
        # Owner 4: long perimeter wall (32 bins, 90 deg apart) => 1.0x
        owners = [1]*6 + [2]*6 + [-3]*6 + [4]*32
        normals = (
            [[1.0, 0.0]]*3 + [[0.0, 1.0]]*3 +
            [[1.0, 0.0]]*6 +
            [[1.0, 0.0]]*3 + [[0.0, 1.0]]*3 +
            [[1.0, 0.0]]*16 + [[0.0, 1.0]]*16
        )
        self.planner.faces.keys = [(i, 0, 0) for i in range(len(owners))]
        self.planner.faces.owners = np.array(owners, dtype=int)
        self.planner.faces.normals = np.array(normals, dtype=float)
        w = self.planner._bin_weights()
        self.assertTrue(np.allclose(w[:6], 3.5))      # true planar multi-face box
        self.assertTrue(np.allclose(w[6:12], 1.0))    # 1-sided chair-wall protrusion
        self.assertTrue(np.allclose(w[12:18], 1.0))   # non-planar chair-leg clump
        self.assertTrue(np.allclose(w[18:], 1.0))     # long perimeter wall




class TestV16LegStallRecovery(unittest.TestCase):
    def setUp(self):
        if not HAS_NUMPY:
            self.skipTest("numpy required")
        import guard_geometry
        self.gg = guard_geometry

    def test_recovery_watch_triggers_fast_on_two_aborts_or_12s_stall(self):
        w = self.gg.RecoveryWatch()
        w.observe((0.0, 0.0), 10.0)
        self.assertFalse(w.due(21.5))
        self.assertTrue(w.due(22.0))  # 12s without >=0.20m progress

        w2 = self.gg.RecoveryWatch()
        w2.observe((0.0, 0.0), 10.0)
        w2.abort((1.0, 0.0))
        self.assertFalse(w2.due(11.0))
        w2.abort((2.0, 0.0))
        self.assertTrue(w2.due(11.0))  # 2 distinct aborts immediately trigger recovery

    def test_clear_window_detects_front_leg_and_rear_open_for_backup(self):
        class FakeScan:
            angle_min = -math.pi
            angle_increment = math.radians(1.0)
            range_min = 0.12
            range_max = 12.0
            def __init__(self, r):
                self.ranges = r

        n = 360
        ranges = np.full(n, 3.0, dtype=float)
        # Put a thin chair/desk leg directly ahead (angle ~0 deg -> index 180) at 0.28 m
        ranges[178:183] = 0.28
        scan = FakeScan(ranges)
        self.assertFalse(self.gg.clear_window(scan, 0.0, 0.0, 0.45))       # front blocked by leg
        self.assertTrue(self.gg.clear_window(scan, 0.0, math.pi, 0.45))    # rear clear -> BackUp safe!
        # Put an obstacle behind as well (angle ~+-180 deg -> index 0..5, 355..359)
        ranges[:8] = 0.25
        ranges[-8:] = 0.25
        self.assertFalse(self.gg.clear_window(scan, 0.0, math.pi, 0.45))   # rear blocked -> BackUp refused!




class TestV16bPostMarkerUnstick(unittest.TestCase):
    def setUp(self):
        if not HAS_NUMPY:
            self.skipTest("numpy required")
        import discrete360
        import guard_geometry
        self.d360 = discrete360
        self.gg = guard_geometry

    def test_consecutive_same_pose_aborts_trigger_recovery(self):
        w = self.gg.RecoveryWatch()
        w.observe((1.0, 2.0), 10.0)
        # Same pose (e.g., stuck stationary approach or 3x no-plan after finding Marker #1)
        w.abort((1.0, 2.0))
        self.assertFalse(w.due(11.0))
        w.abort((1.0, 2.0))
        self.assertFalse(w.due(11.5))
        w.abort((1.0, 2.0))
        self.assertTrue(w.due(12.0))
        # Moving >= 0.20 m clears consecutive aborts
        w.observe((1.3, 2.0), 13.0)
        self.assertEqual(w.consecutive_aborts, 0)

    def test_connected_nav_near_start_recovers_from_inscribed_start_cell(self):
        from osp_mission._r32_navigation_core import Grid
        cells = np.zeros((20, 20), dtype=np.int8)
        # Robot stands at cell (10, 10) which grazed cost=99 (inscribed wall/leg after marker approach)
        cells[10, 10] = 99
        cells[9, 10] = 100  # marker wall directly in front
        cost = Grid(cells, 0.06, (0.0, 0.0, 0.0))
        pose = (10.5 * 0.06, 10.5 * 0.06, 0.0)
        # Stock connected_nav_cells returns all zeros, freezing the robot!
        self.assertFalse(self.d360.connected_nav_cells(cost, pose).any())
        # v16b connected_nav_near_start recovers the full open room from the adjacent clear cell!
        nav = self.d360.connected_nav_near_start(cost, pose)
        self.assertTrue(nav.any())
        self.assertGreater(int(nav.sum()), 300)


    def test_controller_abort_without_plan_failure_counts_toward_recovery(self):
        import types
        from guard_geometry import RecoveryWatch

        # Verify GuardRuntime.nav_result records watch.abort even when failed_plan is False
        # (e.g. MPPI controller ABORTED near a leg or marker wall) and unlocks startup on due().
        from guard_runtime import GuardRuntime
        rt = object.__new__(GuardRuntime)
        rt.watch = RecoveryWatch()
        rt.watch.observe((0.0, 0.0), 0.0)
        rt.failed_plan = False
        rt.phase = None
        rt.startup = True
        rt.owner = types.SimpleNamespace(now=lambda: 5.0)

        goal = {'x': 1.0, 'y': 0.5, 'approach_id': 7}
        rt.nav_result(6, '', goal)
        self.assertEqual(rt.watch.consecutive_aborts, 1)
        self.assertTrue(rt.startup)

        # Two more controller aborts at same marker approach pose trigger due() and unlock startup
        rt.nav_result(6, '', goal)
        rt.nav_result(6, '', goal)
        self.assertTrue(rt.watch.due(5.0))
        self.assertFalse(rt.startup)



class TestV16cCleanCoreAndAcyclicRecovery(unittest.TestCase):
    def test_nonplanar_chair_clump_stays_1x_and_cover_skips_same_spot_guard(self):
        import types
        from discrete360 import Discrete360GuardPlanner
        p = Discrete360GuardPlanner()
        # Planar box (owner >= 0, >=70 deg faces) -> 3.5x; non-planar chair/desk clump (owner < 0) -> 1.0x
        xyz = np.array([
            [0.0, 0.25], [0.0, -0.25], [0.25, 0.0], [-0.25, 0.0],
            [5.0, 0.0], [5.0, 0.25], [5.25, 0.25], [5.25, 0.0],
        ], dtype=float)
        normals = np.array([
            [0, 1], [0, -1], [1, 0], [-1, 0],
            [0, 1], [0, -1], [1, 0], [-1, 0],
        ], dtype=float)
        owners = np.array([7]*4 + [-2]*4, dtype=int)
        keys = [(i, 0, 0) for i in range(len(owners))]
        p.faces = types.SimpleNamespace(xyz=xyz, normals=normals, owners=owners, keys=keys)
        w = p._bin_weights()
        self.assertTrue(np.allclose(w[:4], 3.5))
        self.assertTrue(np.allclose(w[4:], 1.0))
        # cover() MUST skip any candidate within 0.45 m of an already-scanned guard point
        p.visible_rays = lambda pt, ids: np.asarray(ids, dtype=int)
        pts = np.array([[0.0, 0.0], [1.5, 0.0]], dtype=float)
        dists = np.array([0.25, 1.5], dtype=float)
        shadow = np.array([0, 1, 2, 3], dtype=int)
        p.faces = types.SimpleNamespace(
            xyz=np.array([[0.5, 0.0], [0.5, 0.2], [0.5, -0.2], [0.5, 0.1]], dtype=float),
            normals=np.array([[-1, 0], [-1, 0], [-1, 0], [-1, 0]], dtype=float),
            owners=np.array([7, 7, 7, 7], dtype=int),
            keys=[(i, 0, 0) for i in range(4)],
        )
        res = p.cover(pts, dists, shadow, 3.0, guard_dists=np.array([0.10, 2.0]))
        self.assertIsNone(res)

    def test_recovery_strictly_acyclic_and_nav2_min_points_is_6(self):
        import types, yaml
        from pathlib import Path
        from guard_geometry import RecoveryWatch
        from guard_runtime import GuardRuntime

        cfg = yaml.safe_load(Path("/home/ubuntu/mixed74_fast_sector_ws/frozen-config/nav2_hardware_profile.yaml").read_text())
        self.assertEqual(cfg["collision_monitor"]["ros__parameters"]["FootprintApproach"]["min_points"], 6)

        sent = []
        rt = object.__new__(GuardRuntime)
        rt.watch = RecoveryWatch()
        rt.phase = "escape"
        rt.attempt = 0.0
        rt._tried_backup = False
        rt._tried_escape = False
        rt.laser = (object(), 0.0, 20.0)
        rt.front_clear = lambda d: False
        rt.rear_clear = lambda d: True
        rt.drive = types.SimpleNamespace(server_is_ready=lambda: True)
        rt.spin = lambda ang, kind: sent.append(kind)
        rt.escape_drive = lambda: sent.append("guard_escape")
        rt.owner = types.SimpleNamespace(
            now=lambda: 20.0, clock_seconds=lambda: 20.05, rear_clear=True,
            backup=types.SimpleNamespace(server_is_ready=lambda: True),
            get_logger=lambda: types.SimpleNamespace(warning=lambda s: None),
            send=lambda client, goal, kind: sent.append(kind),
            scan_after=False,
        )
        self.assertTrue(rt.recover())
        self.assertEqual(sent, ["guard_backup"])
        rt.completed("guard_backup", 6, "")
        self.assertEqual(rt.phase, "escape_turn_only")
        import guard_runtime as gr_mod
        orig_oh = gr_mod.open_heading
        gr_mod.open_heading = lambda scan, yaw, dist: 0.5
        try:
            self.assertTrue(rt.recover())
        finally:
            gr_mod.open_heading = orig_oh
        self.assertEqual(sent, ["guard_backup", "guard_escape_turn"])
        rt.completed("guard_escape_turn", 6, "")
        self.assertIsNone(rt.phase)
        self.assertEqual(sent.count("guard_backup"), 1)

    def test_frontier_arrival_uses_live_unseen_sector(self):
        import types
        from guard_runtime import GuardRuntime
        rt = GuardRuntime.__new__(GuardRuntime)
        skipped = []
        scanned = []
        rt.watch = types.SimpleNamespace(
            note_abort=lambda *a, **k: None,
            reset_progress=lambda *a, **k: None,
            due=lambda *a, **k: False,
        )
        rt.phase = None
        rt.startup = False
        rt.progress = None
        rt.guard_point = None
        rt._current_map_pose = lambda: (1.0, 2.0, 0.0)
        rt.planner = types.SimpleNamespace(
            unseen_sector=lambda pose: (0.0, 0.0, 0),
            begin_scan=lambda: None,
            end_scan=lambda *a, **k: skipped.append(a),
            reject=lambda *a, **k: None,
        )
        rt.sweep = types.SimpleNamespace(begin=lambda *a, **k: None)
        rt.begin_scan = lambda *a, **k: scanned.append((a, k))
        rt.metrics = lambda: {}
        rt.owner = types.SimpleNamespace(
            inspection_goal={"guard_mode": "frontier", "guard_odom": (1.0, 2.0)},
            now=lambda: 50.0,
            started=0.0,
            rate=types.SimpleNamespace(fps=10.0),
            get_logger=lambda: types.SimpleNamespace(info=lambda s: None),
        )
        rt.watch.failures = []
        rt.watch.consecutive_aborts = 0
        rt.nav_result(4, "", {"guard_mode": "frontier", "guard_odom": (1.0, 2.0)})
        self.assertEqual(len(skipped), 1)
        self.assertEqual(len(scanned), 0)

    def test_v17_convex_locality_optics_and_planar_fallback(self):
        import types
        from discrete360 import Discrete360GuardPlanner, convex_travel_time
        # 1. Convex locality: nearby 2m target with 6 bins MUST beat far 12m target with 20 bins
        t_near = float(convex_travel_time(2.0)) + 4.0
        t_far = float(convex_travel_time(12.0)) + 4.0
        self.assertGreater(6.0 / t_near, 20.0 / t_far)

        # 2. Strict readable optics: 1-frame hit does NOT mark seen at 10fps; 2 frames DO;
        #    too-close (<0.45m) and grazing (>43 deg) are rejected.
        p = Discrete360GuardPlanner()
        p.width = 640
        p.grid = types.SimpleNamespace(cells=np.zeros((100, 100), dtype=np.int8), resolution=0.1, origin=(-5.0, -5.0, 0.0))
        p.faces = types.SimpleNamespace(
            xyz=np.array([
                [1.5, 0.0],   # clean 1.5m head-on
                [0.30, 0.0],  # too close (<0.45m)
                [1.5, 0.0],   # grazing 55 deg normal
            ], dtype=float),
            normals=np.array([
                [-1.0, 0.0],
                [-1.0, 0.0],
                [-math.cos(math.radians(55)), math.sin(math.radians(55))],
            ], dtype=float),
            owners=np.array([1, 2, 3], dtype=int),
            keys=[(1, 0, 0), (2, 0, 0), (3, 0, 0)],
            neighbors=[[0], [1], [2]],
        )
        p.visible_rays = lambda xy, ids: np.asarray(ids, dtype=int)
        # First frame at 10fps: hit count=1, not yet marked seen
        p.observed((0.0, 0.0, 0.0), math.radians(64), 0.1, 10.0)
        self.assertEqual(len(p.seen), 0)
        # Second frame at 10fps: ONLY clean 1.5m head-on bin marked seen (too-close & grazing rejected!)
        p.observed((0.0, 0.0, 0.0), math.radians(64), 0.1, 10.0)
        self.assertEqual(p.seen, {(1, 0, 0)})

        # 3. Fallback 2-view rescue targets planar owner>=0 surfaces, NEVER already-seen chair clumps (owner<0)
        p.fallback = True
        p.seen = {(1, 0, 0), (1, 1, 0), (2, 0, 0), (2, 1, 0)}
        p.near = set()
        p.view_angles = {(1, 0, 0): [0.0], (1, 1, 0): [0.0], (2, 0, 0): [0.0], (2, 1, 0): [0.0]}
        p.faces = types.SimpleNamespace(
            xyz=np.array([[0.0, 0.0], [0.0, 0.25], [3.0, 0.0], [3.0, 0.25]], dtype=float),
            normals=np.array([[1, 0], [1, 0], [1, 0], [1, 0]], dtype=float),
            owners=np.array([5, 5, -2, -2], dtype=int),
            keys=[(1, 0, 0), (1, 1, 0), (2, 0, 0), (2, 1, 0)],
            neighbors=[[0, 1], [0, 1], [2, 3], [2, 3]],
        )
        sh = p.shadow_faces()
        self.assertEqual(list(sh), [0, 1])  # only planar owner=5 included, chair owner=-2 excluded!

if __name__ == '__main__':
    unittest.main(verbosity=2)
