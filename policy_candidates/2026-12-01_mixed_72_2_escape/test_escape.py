import math
from types import SimpleNamespace as NS
from unittest.mock import Mock
from xml.etree import ElementTree as ET

import numpy as np

from osp_mission._r32_navigation_core import Grid
from osp_mission.escape_route import EscapeRoutes, from_observations
from osp_mission.mission import Mission


def scene():
    grid = Grid(np.zeros((60, 60), np.int8), .05, (-1.5, -1.5, 0.))
    pose = np.zeros(3)
    scan = NS(ranges=np.full(360, 3.), angle_min=-math.pi, angle_increment=math.tau/360,
              range_min=.164, range_max=12.)
    return [grid, Grid(grid.cells.copy(), .05, grid.origin), pose, pose, pose, scan,
            np.array([-.04, 0., 0.]), .6, .9, math.radians(15)]


def test_local_and_global_blocked_corridors_and_unknown_endpoints():
    for broken in (0, 1):
        a = scene()
        grid = a[broken]
        grid.cells[:, :] = -1
        assert EscapeRoutes().select(*a) is None
        grid.cells.fill(0)
        grid.cells[24:36, 34:38] = 99
        p, _, _, _ = EscapeRoutes().select(*a)
        assert abs(math.atan2(p[1], p[0])) > .45


def test_no_missing_laser_sector_or_near_obstacle():
    a = scene()
    a[5].ranges[:] = np.nan
    assert EscapeRoutes().select(*a) is None
    a[5].ranges[:] = .7
    assert EscapeRoutes().select(*a) is None
    a[5].ranges[:] = np.inf
    assert EscapeRoutes().select(*a) is not None


def test_exhausted_nearby_attempts_survive_map_shift_and_reset_after_departure():
    a = scene()
    state = EscapeRoutes()
    used = []
    while (choice := state.select(*a)) is not None:
        _, _, end, cost = choice
        assert all(np.linalg.norm(end-q) >= .24 for q in used)
        used.append(end)
        state.attempts.append((end, cost))
    assert len(used) >= 4
    a[2] = np.array([.2, .1, 0.])
    assert state.select(*a) is None
    a[4] = np.array([.31, 0., 0.])
    assert state.select(*a) is not None


def test_stale_grids_never_dispatch():
    from builtin_interfaces.msg import Time
    old = NS(header=NS(stamp=Time(sec=1), frame_id='map'))
    node = NS(hybrid=NS(drive=NS(costmap=old),local_cost=old),latest_scan=old,clock_seconds=lambda:10.)
    assert from_observations(node, .6, .9, math.radians(15)) is None


def test_only_recovery_gets_smac_tree_and_same_mppi():
    from nav2_msgs.action import NavigateToPose
    from builtin_interfaces.msg import Time
    m = NS(now=lambda:4., navigation_flow=None, hybrid=None, p=lambda k:'map',
           get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Time())), nav=object(), send=Mock())
    assert Mission.send_open_escape(m, 1., 2., 0., use_recovery_grid=True)
    _, nav_goal, kind = m.send.call_args.args
    assert isinstance(nav_goal, NavigateToPose.Goal) and kind == 'nav'
    tree = ET.parse(nav_goal.behavior_tree)
    assert tree.find('.//ComputePathToPose').get('planner_id') == 'RecoveryGrid'
    assert tree.find('.//FollowPath').get('controller_id') == 'FollowPath'
    assert Mission.send_open_escape(m, 1., 2., 0.)
    assert not m.send.call_args.args[1].behavior_tree


def test_live_callbacks_issue_distinct_native_navigation_goals_from_fresh_frames():
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid

    stamp = Time(sec=10)
    def costmap(frame):
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = frame, stamp
        msg.info.width = msg.info.height = 60
        msg.info.resolution = .05
        msg.info.origin.position.x = msg.info.origin.position.y = -1.5
        msg.info.origin.orientation.w = 1.
        msg.data = [0]*3600
        return msg
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    timer = [10.]
    a = scene()
    scan = a[5]
    scan.header = NS(stamp=stamp,frame_id='laser')
    schedule = NS(wall_lap=Mock())
    owner = NS(p=lambda key:{'use_sim_time':True,'map_frame':'map','base_frame':'base_link','odom_frame':'odom'}[key],
               hybrid=NS(drive=NS(costmap=costmap('map')),local_cost=costmap('odom'),schedule=schedule),
               latest_scan=scan, escape_routes=EscapeRoutes(), tf=NS(lookup_transform=lambda *args:tf),
               now=lambda:timer[0],clock_seconds=lambda:timer[0],get_logger=lambda:Mock(),navigation_flow=None,
               get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:stamp)), nav=object(),send=Mock())
    owner.send_open_escape=lambda *args,**kwargs:Mission.send_open_escape(owner,*args,**kwargs)
    assert Mission.open_escape(owner)
    assert not Mission.open_escape(owner)
    timer[0] += 2.
    stamp.sec = 12
    assert Mission.open_escape(owner)
    points = []
    for args, _ in owner.send.call_args_list:
        goal = args[1]
        assert goal.behavior_tree.endswith('recovery.xml')
        points.append((goal.pose.pose.position.x,goal.pose.pose.position.y))
    assert math.dist(*points) >= .24
