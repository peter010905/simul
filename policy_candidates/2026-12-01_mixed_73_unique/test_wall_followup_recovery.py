import math
from types import SimpleNamespace

import numpy as np
import pytest

from osp_mission._r32_navigation_core import Grid, connected_nav_cells
from osp_mission.bearing_advance import BearingAdvance
from osp_mission.dwell_peek import needs_dwell
from osp_mission.live_obstacles import LiveObjects
from osp_mission.stall_recovery import StallRecovery
from osp_mission.wall_coverage_map import WallCoverageMap


def room():
    cells = np.zeros((101, 184), dtype=np.int8)
    cells[:, 170] = 100
    cells[:, 171:] = -1
    return Grid(cells, .05, (0., -2.525, 0.))


def choose(advance, grid, cost=None, known=(), now=40., veto=lambda _: False):
    cost = grid if cost is None else cost
    walls = WallCoverageMap()
    walls.update(grid, LiveObjects(grid))
    pose = (1., 0., 0.)
    safe, routes = grid.reachable(pose[:2], .32)
    nav = connected_nav_cells(cost, pose)
    return advance.wall.choose(walls, grid, cost, safe, nav, routes, pose,
                               (0., 0., 0.), known, now, 500., veto)


def observe(advance, stamp, origin=(.25, 0.), verified=True):
    return advance.observe(dict(id=857, stamp=stamp, origin_odom=origin, yaw_odom=0.,
                                pixels=6., verified=verified, weak_quality=True, fps=10.), stamp)


def test_small_verified_wall_cue_can_be_followed_after_the_tiny_relook():
    grid = room()
    advance = BearingAdvance()
    assert observe(advance, 10.) is None
    assert choose(advance, grid) is None
    assert observe(advance, 10.1) == 'strong'
    advance.attempts.append((857, 10.1, (.25, 0.), 6.))
    goal = choose(advance, grid, now=90.)
    assert goal['bearing_tier'] == 'wall_normal' and needs_dwell(goal)
    assert goal['bearing_advance_id'] == 857
    assert abs(math.remainder(goal['yaw'], math.tau)) < 1e-8
    assert 1.2-1e-8 <= goal['bearing_wall_target'][0]-goal['x'] <= 1.6+1e-8
    assert 5. <= goal['distance'] <= 9.
    assert choose(advance, grid, known={857}) is None
    assert choose(advance, grid, now=131.) is None
    advance.dispatched(goal)
    assert len(advance.attempts) == 1
    assert choose(advance, grid) is None
    observe(advance, 42., (2., 0.))
    observe(advance, 42.1, (2., 0.))
    second = choose(advance, grid, now=43.)
    assert second is not None
    assert math.dist((goal['x'], goal['y']), (second['x'], second['y'])) >= .45
    advance.dispatched(second)
    assert choose(advance, grid, now=44.) is None


def test_wall_cue_rejects_soft_hits_occlusion_and_disconnected_routes():
    grid = room()
    advance = BearingAdvance()
    for stamp in (10., 10.1, 10.2):
        observe(advance, stamp, verified=False)
    assert choose(advance, grid) is None
    observe(advance, 11.)
    observe(advance, 11.1)
    assert choose(advance, grid) is not None
    assert choose(advance, grid, veto=lambda _: True) is None
    cost = room()
    cost.cells[:, 58:62] = 100
    assert choose(advance, grid, cost) is None
    grid.cells[49:52, 79:82] = 100
    assert choose(advance, grid) is None


def tracker():
    stall = StallRecovery.__new__(StallRecovery)
    stall.site = stall.anchor = stall.progress_at = None
    stall.observe((0., 0.), 0.)
    return stall


def test_post_backup_attempt_survives_small_motions_in_same_stall_site():
    stall = tracker()
    stall.backup_result(4)
    stall.observe((-.21, 0.), 3.)
    assert stall.due(3.)
    assert stall.allows_backup()
    stall.checked_post_backup = True
    stall.post_backup = False
    stall.attempts_here = 1
    stall.backup_result(4)
    stall.observe((-.41, 0.), 20.)
    assert stall.attempts_here == 1
    assert not stall.allows_backup()
    stall.observe((.05, 0.), 22.)
    assert not stall.allows_backup()
    stall.observe((.57, 0.), 25.)
    assert stall.allows_backup()
    assert stall.attempts_here == 0
    assert not stall.due(25.)


def test_two_rejected_backups_trigger_collision_checked_recovery_path():
    stall = tracker()
    stall.backup_result(5)
    assert stall.allows_backup()
    stall.backup_result(6)
    assert not stall.due(2.)
    stall.backup_result(6)
    assert not stall.allows_backup() and stall.due(3.)


def test_post_backup_dispatches_short_nav2_route_before_clearing(monkeypatch):
    pytest.importorskip('nav2_msgs.action')
    from osp_mission import stall_recovery

    stall = tracker()
    stall.backup_result(4)
    stall.clear_started = None
    attempts, goals = [], []
    stall.mission = SimpleNamespace(
        now=lambda: 3., pending=False, goal_handle=None, contact_pending=False,
        contact_inspection=SimpleNamespace(phase=None, pressed=False),
        escape_routes=SimpleNamespace(attempts=attempts),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        send_open_escape=lambda *args, **kw: goals.append((args, kw)) or True)
    monkeypatch.setattr(stall_recovery, 'from_observations',
                        lambda *_: ((.60, 0.), 0., np.array([.6, 0.]), 8.))
    assert stall.tick()
    assert goals == [((.6, 0., 0.), dict(use_recovery_grid=True, slow=True))]
    assert len(attempts) == 1 and not stall.post_backup
