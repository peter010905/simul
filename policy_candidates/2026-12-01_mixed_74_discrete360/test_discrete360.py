import math
from statistics import median
from time import perf_counter
from types import SimpleNamespace

import numpy as np
import pytest

from osp_mission._r32_navigation_core import Grid
from osp_mission.discrete360 import Discrete360GuardPlanner, camera_ranges, coarse_grid
from osp_mission.guard_geometry import RegistrationHold, RecoveryWatch, ScanSweep, clear_window, open_heading
from osp_mission.live_obstacles import LiveObjects, chair_virtual_wall, disk

TF = (0., 0., 0.)


def room(chairs=False, obstacles=True, size=(260, 320)):
    cells = np.zeros(size, dtype=np.int8)
    cells[[0,-1],:] = 100
    cells[:,[0,-1]] = 100
    cells[134:145,140:151] = 100
    cells[144:146,50:52] = cells[144:146,74:76] = 100
    if obstacles:
        cells[65:92,68:74] = 100
        cells[86:111,198:220] = 100
    if chairs:
        for r, c in [(35,45), (35,49), (39,45), (39,49)]:
            cells[r,c] = 100
    return Grid(cells, .05, (0.,0.,0.))


def test_sparse_spacing_and_shadow_cover_and_failure_exclusion():
    grid = room()
    p = Discrete360GuardPlanner()
    p.update(grid, LiveObjects(grid), 0.)
    assert p.coarse.resolution == .25
    start = (3.25,4.5,0.)
    p.guards = [start[:2]]
    g = p.choose(grid, start, TF, 20., 580.)
    assert g['guard_mode'] == 'sparse'
    assert math.dist((g['x'],g['y']),start[:2]) >= 3.
    p.reject((g['x'],g['y']),20.)
    g2 = p.choose(grid, start, TF, 21., 579.)
    assert math.dist((g['x'],g['y']),(g2['x'],g2['y'])) >= .60
    shadow = p.choose(grid, start, TF, 210., 390.)
    assert p.stage == 2 and shadow['guard_mode'] == 'shadow' and shadow['guard_gain'] > 1
    assert shadow['guard_sector'] <= math.tau


def test_spacing_exhaustion_switches_early():
    grid = room(obstacles=False)
    p=Discrete360GuardPlanner()
    p.update(grid, LiveObjects(grid), 0.)
    p.guards = [(float(x),float(y)) for x in range(1,17,2) for y in range(1,14,2)]
    g=p.choose(grid, (5.,5.,0.), TF, 22., 578.)
    assert p.stage == 2 and g['guard_mode'] == 'shadow'


def test_camera_only_marks_clear_facing_surfaces_at_capture_speed():
    grid = room()
    planner = Discrete360GuardPlanner()
    planner.update(grid, LiveObjects(grid), 0.)
    planner.begin_scan()
    planner.observed((2., 4., math.pi), 1.2, .51, 10.)
    planner.observed((2., 4., math.pi), 1.2, .30, 5.)
    assert not planner.seen and not planner.scan_faces
    planner.observed((2., 4., math.pi), 1.2, .10, 5.)
    left = planner.seen.copy()
    assert left
    planner.end_scan(False, (2.,4.), True)
    assert not planner.attempted
    planner.begin_scan()
    planner.observed((2., 4., math.pi), 1.2, .10, 5.)
    planner.end_scan(True, (2.,4.), True)
    assert left <= planner.attempted
    assert len(planner.attempted) < len(planner.faces.keys)
    assert planner.guards == [(2.,4.)]
    planner.fallback = True
    assert len(planner.shadow_faces()) >= 2
    assert camera_ranges(250) == (3.,2.5) and camera_ranges(640) == (3.2,2.6)
    assert camera_ranges(1280) == (4.2,3.6)


def test_chair_classification_and_downsampling_under_50_ms():
    grid = room(chairs=True)
    no_chairs = LiveObjects(room())
    timings = []
    for _ in range(7):
        before = perf_counter()
        objects = LiveObjects(grid)
        reduced = coarse_grid(Grid(np.where(objects.virtual, 100, grid.cells), .05, grid.origin))
        timings.append((perf_counter()-before)*1000)
    milliseconds = median(timings)
    assert objects.virtual[37,47] and not no_chairs.virtual.any()
    assert objects.legs[144,50] and not objects.virtual[144,50]
    assert reduced.cells[reduced.index(2.35,1.85)] == 100
    assert milliseconds < 50., f'{milliseconds:.1f} ms'


def test_near_registration_keeps_post_registration_pose_window():
    hold = RegistrationHold()
    hold.add({857})
    hold.tick(248.684, True, {857})
    assert hold.active
    hold.tick(248.72, False, {857})
    hold.tick(249.069, False, {857})
    assert hold.active
    hold.tick(249.071, False, {857})
    assert not hold.active


def test_four_distinct_navfn_failures_and_open_side_stop():
    watch = RecoveryWatch()
    watch.observe((0.,0.),0.)
    for x in (1.,2.,3.,3.):
        watch.abort((x,0.))
    assert not watch.due(19.9) and watch.due(20.)
    watch.abort((4.,0.))
    assert watch.due(5.)
    scan=SimpleNamespace(ranges=np.full(360,.27),angle_min=-math.pi,
                         angle_increment=math.tau/360, range_min=.16,range_max=12.)
    scan.ranges[210:261]=2.
    angle=open_heading(scan,0.)
    assert math.radians(50) < angle < math.radians(60)
    assert not clear_window(scan,0.,0.,.30)
    assert clear_window(scan,-angle,0.,.75)
    scan.ranges[235]=.28
    assert not clear_window(scan,-angle,0.,.30)
    assert open_heading(scan,0.) is None


def test_stop_exposures_and_exact_full_turn():
    sweep=ScanSweep()
    clock=0.
    sweep.begin(clock,5.,False,math.tau,1.2)
    for step in range(6):
        sweep.frame(clock+.2)
        assert sweep.step(clock+.401)[0] == 'hold'
        sweep.frame(clock+.405)
        assert sweep.step(clock+.41) == ('rotate',math.tau/6)
        clock+=2.
        sweep.turn_result(True,clock)
    sweep.frame(clock+.2)
    sweep.frame(clock+.4)
    assert sweep.step(clock+.41)[0] == 'finish'


def test_recovery_clears_replans_then_rotates_and_drives(monkeypatch):
    pytest.importorskip('nav2_msgs.action')
    from osp_mission.guard_runtime import GuardRuntime

    tick = [0.]
    sent, logs = [], []
    runtime = GuardRuntime.__new__(GuardRuntime)
    owner = SimpleNamespace(now=lambda:tick[0], clock_seconds=lambda:tick[0],
                            zero=lambda:None, spin='spin',
                            send=lambda client, goal, kind:sent.append((client, goal, kind)),
                            get_logger=lambda:SimpleNamespace(warning=logs.append))
    runtime.owner = owner
    runtime.watch = RecoveryWatch()
    for x in range(4):
        runtime.watch.abort((x,0.))
    runtime.phase = None
    runtime.sweep = SimpleNamespace(active=False)
    runtime.attempt = -math.inf
    cleared = []
    runtime.clear = [SimpleNamespace(service_is_ready=lambda:True,
                                     call_async=lambda req:cleared.append(req) or SimpleNamespace(done=lambda:True))
                     for _ in range(2)]
    runtime.drive = SimpleNamespace(server_is_ready=lambda:True)
    monkeypatch.setattr('osp_mission.guard_runtime.open_heading', lambda *_: .7)
    monkeypatch.setattr(runtime,'front_clear',lambda _:True)
    assert runtime.recover() and len(cleared) == 2
    assert runtime.phase == 'retry'
    tick[0] = 8.1
    assert not sent
    runtime.laser = (None,0.,8.1)
    assert runtime.recover() and sent[-1][2] == 'guard_escape_turn'
    runtime.completed('guard_escape_turn', 4, '')
    assert runtime.recover() and sent[-1][2] == 'guard_escape'
    assert sent[-1][1].speed == .15 and sent[-1][1].target.x == .45


def test_virtual_wall_morphology_matches_frozen_disk_operation():
    from scipy import ndimage
    dense = np.zeros((95,120),dtype=bool)
    for rr, cc in ((2,3),(3,6),(6,2),(6,6),(40,40),(45,40),(40,45),(45,45)):
        dense[rr,cc] = True
    seeds = ndimage.binary_dilation(dense, structure=disk(.12,.05))
    expected = ndimage.binary_fill_holes(ndimage.binary_closing(seeds, structure=disk(.40,.05)) | seeds)
    assert np.array_equal(chair_virtual_wall(dense,.05), expected)
