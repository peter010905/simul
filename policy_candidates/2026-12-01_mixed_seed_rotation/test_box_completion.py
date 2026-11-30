from unittest.mock import Mock

import numpy as np
from scipy import ndimage

from osp_mission._r32_navigation_core import Grid
from osp_mission.box_batch import BoxBatch
from osp_mission.box_orbit import BoxOrbit
from osp_mission.center_wall import CenterWall, surface_cells
from osp_mission.live_obstacles import LiveObjects
from osp_mission.marked_boxes import MarkedBoxes
from osp_mission.wall_coverage_map import WallCoverageMap


def room():
    cells = np.zeros((140, 160), np.int8)
    # Two partial SLAM returns, each consisting of one long face and one corner.
    for row, col in ((38, 39), (90, 84)):
        cells[row, col:col + 23] = 100
        cells[row:row + 5, col] = 100
    return Grid(cells, .05, (0., 0., 0.))


def test_wall_and_orbit_skip_only_registered_box_even_in_fallback():
    grid = room()
    marked = MarkedBoxes()
    pose = (2.5, .6, 1.57)
    surface_cells(grid, pose, marked, {17: grid.world(42, 39)})
    assert list(marked.markers) == [17]
    wall = WallCoverageMap()
    objects = LiveObjects(grid)
    wall.update(grid, objects)
    clearance = ndimage.distance_transform_edt(grid.cells == 0) * grid.resolution
    _, routes = grid.reachable(pose[:2], .32)
    args = (grid, grid, routes, clearance, pose, 200., lambda _: False, objects)
    wall_goal = wall.choose(*args)
    assert wall_goal and marked.completed_surface[grid.index(*wall_goal['surface_map'])]
    for fallback in (False, True):
        wall.fallback = fallback
        wall.max_dist = 1.4 if fallback else 2.2
        chosen = wall.choose(*args, completed_surface=marked.completed_surface)
        assert chosen and 83 <= grid.index(*chosen['surface_map'])[1] <= 107
    # The exclusion is attached to surface geometry on both sides of the print.
    assert marked.completed_surface[38, 50] and not marked.completed_surface[37, 70]
    batch = BoxBatch()
    first, second = grid.world(40, 50), grid.world(92, 95)
    batch.update([first, second], marked.markers.values(), pose[:2])
    orbit = BoxOrbit()
    def pending(center):
        return orbit.pending(dict(center=center, bearings=[0.], blocked=[], started=None), batch.completed, 200.)
    assert not pending(first) and pending(second)


def test_ambiguous_withdrawn_and_wall_ids_leave_exploration_open():
    grid = room()
    marked = MarkedBoxes()
    pose = (.5, .5, 0.)
    surface_cells(grid, pose, marked, {17: grid.world(38, 50)})
    assert marked.completed_surface is not None
    surface_cells(grid, pose, marked, {})
    assert marked.completed_surface is None
    grid.cells[41:47, 48:62] = 100
    grid.cells[121:123, 10:145] = 100
    surface_cells(grid, pose, marked, {31: grid.world(39.5, 50), 33: grid.world(121, 80)})
    assert not marked.by_component and marked.completed_surface is None


def test_confirmed_marker_approach_precedes_every_surface_exclusion():
    grid = room()
    policy = CenterWall()
    approach = Mock()
    close_rgb_goal = {'approach_id': 17}
    approach.routed_approach.return_value = close_rgb_goal
    target = {17: grid.world(42, 39)}
    selected = policy.decide(grid, grid, (2.5, .6, 1.57), (0., 0., 0.),
                             np.zeros((4,) + grid.cells.shape), 200., 600., lambda _:False,
                             pending_approach=(approach, target, 200.))
    assert selected is close_rgb_goal
    approach.routed_approach.assert_called_once()
