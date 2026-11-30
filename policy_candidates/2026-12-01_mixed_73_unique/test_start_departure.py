from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
from osp_mission.mission import Mission


def owner():
    return NS(first_departure_pending=True,p=lambda key:True,targets={},now=lambda:2.,started=0.,
              last_recovery=-100.,backup=NS(server_is_ready=lambda:True),rear_clear=True,
              navigation_flow=None,open_escape=Mock(return_value=True),zero=Mock(),
              get_logger=Mock(),empty_plans=1)


def test_disconnected_start_prefers_existing_observed_corridor_once():
    node=owner()
    lap=NS(phase='perimeter',misses=2)
    routes=np.full((8,8),np.inf)
    assert Mission.start_departure(node,lap,routes)
    assert not Mission.start_departure(node,lap,routes)
    node.open_escape.assert_called_once_with()
    node.zero.assert_not_called()


def test_start_with_any_reachable_route_or_pending_wall_keeps_normal_planner():
    for change in ('connected','first_miss','late','registered','sent_navigation','physical'):
        node=owner()
        lap=NS(phase='perimeter',misses=2)
        routes=np.full((8,8),np.inf)
        if change=='connected': routes[0,0]=1.
        if change=='first_miss': lap.misses=1
        if change=='late': node.now=lambda:10.
        if change=='registered': node.targets={121:object()}
        if change=='sent_navigation': node.first_departure_pending=False
        if change=='physical': node.p=lambda key:False
        assert not Mission.start_departure(node,lap,routes)
        node.open_escape.assert_not_called()


def test_blocked_forward_still_requires_a_clear_rear_and_available_behavior():
    for clear,ready,allowed,recent,expected in [(True,True,True,False,True),(False,True,True,False,False),
                                                (True,False,True,False,False),(True,True,False,False,False),
                                                (True,True,True,True,False)]:
        node=owner();node.open_escape.return_value=False
        node.rear_clear=clear;node.backup=NS(server_is_ready=lambda:ready)
        node.navigation_flow=NS(backup_allowed=lambda now:allowed)
        if recent:node.last_recovery=1.
        result=Mission.start_departure(node,NS(phase='perimeter',misses=2),np.full((8,8),np.inf))
        assert result==expected and not node.first_departure_pending
        assert bool(getattr(node,'recovery_pending',False))==expected
        if expected:assert node.plan_after==2. and not node.scan_after
