"""Exercise actual mission cancellation/result callbacks and connected alternate selection."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from nav_msgs.msg import OccupancyGrid
from osp_mission._r32_navigation_core import Grid
from osp_mission.bearing_advance import BearingAdvance
from osp_mission.lifecycle_readiness import Nav2Readiness
from osp_mission.live_obstacles import LiveObjects
from osp_mission.marker_pair import soft_pattern, strict_pattern
from osp_mission.mission import Mission
from osp_mission.phased_hybrid import PhasedHybrid
from osp_mission.wall_lap import ContinuousWallLap


def stop(x):
    return dict(wall_lap=True, lap_pose_odom=(x, 1.), lap_surface_odom=(x, 0.),
                lap_normal_odom=math.pi/2, lap_tangent_odom=0., lap_advance_m=x)


def test_sensor_cancellation_and_reissue_credit_the_same_context_once():
    lap = ContinuousWallLap()
    command = NS(pose=NS(header=NS(stamp=0), position=(-48.95,18.39)))
    owner = NS(now=lambda:23., started=0., state='running', kind='nav',
               active_goal=command, sensor_interruptions=0, get_logger=lambda: Mock(),
               nav=object(), send=Mock(), get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:1)),
               goal_handle=Mock(), cancel_reason='', hybrid=NS(schedule=NS(wall_lap=lap,
               region_transit=Mock(), face_result=Mock(), box_recovery=Mock())))
    lap.dispatched(stop(2.))
    lap.position(2., 1., 20.)
    assert lap.entry is None and not lap.arrivals
    Mission.cancel_action(owner, 'nav2_unavailable')
    owner.goal_handle.cancel_goal_async.assert_called_once()
    Mission.completed(owner, NS(result=lambda:NS(status=5)))
    assert owner.resume_action[0] == 'nav' and owner.resume_action[1] == command
    assert lap.active and not lap.arrivals and not lap.report()['entered_wall']
    owner.cancel_reason = ''
    pending = owner.resume_action[1]
    Mission.resume_after_sensors(owner, None)
    owner.send.assert_called_once_with(owner.nav, pending, 'nav')
    assert owner.resume_action is None and pending.pose.header.stamp == 1
    owner.active_goal = pending
    Mission.completed(owner, NS(result=lambda:NS(status=4)))
    assert lap.report()['entered_wall'] and lap.report()['confirmed_stops'] == 1
    lap.result(4, 25.)
    assert len(lap.arrivals) == len(lap.visited) == 1
    assert not lap.accept_stop(stop(2.4), True, False, None, None)


@pytest.mark.parametrize('status', [5, 6])
def test_failed_surface_expires_without_an_arrival(status):
    lap = ContinuousWallLap()
    goal = stop(2.)
    lap.dispatched(goal)
    lap.result(status, 20.)
    for now, allowed in [(34.99, False), (35., True)]:
        lap.expire(now, 600.)
        assert lap.accept_stop(goal, True, False, None, None) == allowed
    assert not lap.visited and not lap.arrivals


def test_wait_limits_and_spacing_bounds():
    for entered, limit in [(False, 25.), (True, 12.)]:
        lap = ContinuousWallLap()
        if entered:
            lap.dispatched(stop(2.))
            lap.result(4, 1.)
        for elapsed in (3., 3.+limit-.001):
            lap._wait(elapsed, 'no_path')
            assert lap.phase == 'perimeter'
        lap._wait(3.+limit, 'no_path')
        assert lap.phase == 'interior'
    lap = ContinuousWallLap()
    assert lap.spacing == 2.5
    for arc, ok in [(1.19, False), (1.2,True),(2.,True),(4.9,True),(5.,True),(5.01,False)]:
        assert lap.accept_stop(stop(arc), False, False, None, None) == ok


def test_second_missing_wall_uses_connected_alternate_within_same_decision():
    cells = np.zeros((80,80), np.int8)
    cells[:,52:55] = 100
    grid = Grid(cells, .05, (0.,0.,0.))
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = 10
    msg.info.width = msg.info.height = 80
    msg.info.origin.orientation.w = 1.
    msg.info.resolution = .05
    msg.data = list(map(int,cells.flat))
    schedule_owner = NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=10_000_000_000)),
                        p=lambda k:{'map_frame':'map','duration':600.,'use_sim_time':True}[k],
                        now=lambda:10., started=0., map=msg, live_objects=LiveObjects(grid),
                        targets={}, navigation_flow=None, excluded=[], approach=Mock(),
                        weights=np.ones(5), policy_choose=lambda alts,w:alts[0])
    schedule_owner.approach.routed_approach.return_value = None
    hybrid = PhasedHybrid()
    hybrid.drive.costmap = msg
    hybrid.memory.choose = Mock(return_value=None)
    lap = hybrid.schedule.wall_lap
    lap.choose = lambda *args:lap._wait(10., 'blocked')
    inaccessible = dict(x=3.5,y=2.,features=np.ones(5), stationary=False)
    connected = dict(x=1.8,y=2.,features=np.ones(5), stationary=False)
    args = (schedule_owner,inaccessible,cells,np.zeros((4,80,80)),(1.,2.,0.),(0.,0.,0.))
    assert hybrid.select(*args, choices=[inaccessible,connected]) is None
    goal = hybrid.select(*args, choices=[inaccessible,connected])
    assert goal['x'] == 1.8 and goal['r32_kind'] == 'interior_frontier'
    assert hybrid.schedule.reason == 'connected_perimeter_alternative'


def test_readiness_grace_is_only_for_inflight_goals_and_resets():
    health = Nav2Readiness(NS(create_client=lambda *_: None))
    assert not health.permits(False, False, 0.)
    assert health.permits(False, True, 3.) and health.permits(False, True, 4.49)
    assert not health.permits(False, True, 4.5)
    assert health.permits(True, True, 5.) and health.permits(False, True, 5.1)


def test_recorded_jpeg_cell_patterns():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    rows = json.loads(Path(__file__).with_name('pattern_samples.json').read_text())
    got = []
    for row in rows:
        draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        sample = np.asarray(row['cells']), draw(d,row['id'],7) != 0
        if row['seed'] == 3701:
            assert not strict_pattern(sample) and not soft_pattern(sample)
        else:
            assert soft_pattern(sample)
            got.append(strict_pattern(sample))
    assert got == [True, True, False, False, True]


def test_archive_repeated_quality_and_direction_ban_preserve_strong():
    state = BearingAdvance()
    def see(t, angle=.15, verified=False, quality=True):
        return state.observe(dict(id=154, origin_odom=(0.,0.), stamp=t, yaw_odom=angle,
                                  pixels=8., fps=5., verified=verified, weak_quality=quality),t)
    see(.5, quality=False)
    see(1.)
    see(1.)
    assert not state.archive
    see(1.2,.23)
    assert not state.archive
    see(1.4,.16)
    assert len(state.archive)==1
    assert see(1.6,.17)=='soft'
    grid = Grid(np.zeros((100,100),np.int8),.1,(-5.,-5.,0.))
    free = grid.cells==0
    def choose(strong):
        return state.choose(grid,grid,free,free,np.ones_like(free,float),(0.,0.,0.),
                            (0.,0.,0.),set(),2.5,300.,lambda g:False,strong_only=strong)
    assert choose(True) is None
    goal = choose(False)
    assert goal['bearing_tier']=='soft'
    state.missed(goal)
    assert state.banned(154,.50) and not state.banned(155,.17)
    assert choose(False) is None
    see(2.,verified=True)
    assert see(2.2,verified=True)=='strong'
    assert choose(True)['bearing_tier']=='strong'



def test_deferred_soft_cue_remains_available_after_perimeter_protection():
    state = BearingAdvance()
    for t in (3.,3.2,3.4):
        state.observe(dict(id=154, stamp=t, origin_odom=(0.,0.), yaw_odom=.1,
                           pixels=8., weak_quality=True), t, defer_soft=True)
    grid = Grid(np.zeros((100,100),np.int8),.1,(-5.,-5.,0.))
    free = grid.cells == 0
    args = (grid,grid,free,free,np.ones_like(free,float),(0.,0.,0.),(0.,0.,0.),set(),123.,400.,lambda g:False)
    assert state.choose(*args, strong_only=True) is None
    goal = state.choose(*args)
    assert goal['bearing_tier'] == 'soft'
    state.dispatched(goal)
    assert state.choose(*args) is None


def test_map_cache_keeps_newest_line_of_sight_and_rebuilds_on_deadline():
    from osp_mission.wall_coverage_map import WallCoverageMap
    cells = np.zeros((80,80),np.int8)
    cells[10,10:60]=100
    prior = Grid(cells,.05,(0.,0.,0.))
    newer = Grid(cells.copy(),.05,(0.,0.,0.))
    newer.cells[40,10:60]=100
    wall=WallCoverageMap()
    wall.update(prior,LiveObjects(prior),10.)
    count=len(wall.keys)
    wall.update(newer,LiveObjects(newer),10.5)
    assert wall.grid is newer and wall.fitted_grid is prior
    wall.refresh(11.99)
    assert len(wall.keys)==count
    wall.refresh(12.)
    assert wall.fitted_grid is newer and len(wall.keys)>count
    wall.update(prior,LiveObjects(prior),1.)
    assert wall.fitted_grid is prior


def test_completed_peek_goes_straight_to_planning_even_with_a_generic_bearing():
    from osp_mission.dwell_peek import DwellPeek
    from osp_mission.navigation_flow import NavigationFlow
    from osp_mission.contact_inspection import ContactInspection

    class Planning(Exception):
        pass

    state, dwell = BearingAdvance(), DwellPeek()
    goal = dict(bearing_advance_id=154, bearing_yaw=.4, bearing_tier='soft')
    dwell.arrive(goal, 8., 10.)
    for stage,time in enumerate((8.,8.6,9.2)):
        dwell.frame(time+.05,(0.,0.))
        dwell.frame(time+.17,(0.,0.))
        if stage<2:
            assert dwell.tick(time+.4)
            dwell.spun(True,time+.6,10.)
    guard=ContactInspection()
    guard.bearing=(9.9,.4)
    guard.position=(2.,0.)
    owner=NS(state='running', targets={}, collision_count=0, started=0., now=lambda:10.,
             clock_seconds=lambda:10., status=Mock(), p=lambda key:600., ready=lambda:True,
             goal_handle=None, pending=False, plan_after=0., recovery_pending=False,
             contact_pending=False, scan_after=False, spin_blocked_until=0., initial_scan=False,
             kind='nav', cancel_reason='', navigation_flow=NavigationFlow(), marker_look=Mock(),
             face_look=NS(pending=None), contact_inspection=guard, dwell=dwell, send=Mock(),
             camera_diagnostics={'accepted':3},
             hybrid=NS(schedule=NS(bearing_advance=state)), get_logger=lambda:Mock())
    owner.marker_look.pending=None
    owner.marker_look.clear.side_effect=Planning
    with pytest.raises(Planning):
        Mission.tick(owner)
    owner.send.assert_not_called()
    assert dwell.phase=='idle' and state.banned(154,.4) and guard.last_look==10.
