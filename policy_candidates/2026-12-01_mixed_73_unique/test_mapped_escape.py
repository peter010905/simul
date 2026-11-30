import math
from types import SimpleNamespace

import numpy as np

from osp_mission._r32_navigation_core import Grid
from osp_mission.adaptive_faces import clearance_grid
from osp_mission.escape_route import EscapeRoutes, returns_to_observed_space


def floor():
    return Grid(np.zeros((61, 61), dtype=np.int8), .05, (-1.525, -1.525, 0.))


def test_free_costmaps_cannot_send_robot_further_into_unknown():
    cost = floor()
    slam = floor()
    slam.cells[:, 25:] = -1
    pose = np.array([-.20, 0., 0.])
    scan = SimpleNamespace(ranges=np.full(360, 3.), angle_min=-math.pi,
                           angle_increment=math.tau/360, range_min=.16, range_max=12.)
    inputs = [cost, cost, pose, pose, pose, scan, np.zeros(3), .60, .90, math.radians(15)]
    planner = EscapeRoutes(require_observed_space=True)
    assert planner.select(*inputs) is None
    point, _, _, _ = planner.select(*inputs, slam_grid=slam)
    assert point[0] < -.48
    scan.ranges[:] = .4
    assert planner.select(*inputs, slam_grid=slam) is None


def test_only_initial_unknown_is_allowed_and_endpoint_needs_robot_clearance():
    grid = floor()
    pose = np.zeros(3)
    distances = np.linspace(0., .6, 25)
    def allowed():
        return returns_to_observed_space(grid, clearance_grid(grid), pose, 0., distances)
    grid.cells[:, :33] = -1
    assert allowed()
    grid.cells[:, 34] = -1
    assert not allowed()
    grid.cells[:, 34] = 0
    grid.cells[30, 31] = 100
    assert not allowed()
    grid.cells[30, 31] = -1
    grid.cells[33, 42] = -1
    assert not allowed()
