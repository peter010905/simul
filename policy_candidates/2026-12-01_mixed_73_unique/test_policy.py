"""Run against the staged candidate with its active ROS installation."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from osp_mission.marker_approach import MarkerApproach, search_open
from osp_mission.marker_focus import MarkerFocus
from osp_mission.mission import Mission

EVIDENCE = json.loads((Path(__file__).parent/'regression_inputs.json').read_text())


def test_full_roster_still_requires_close_evidence():
    roster = dict.fromkeys(EVIDENCE['registered_ids'], (1.,0.))
    approach = MarkerApproach(3)
    assert not search_open(approach, roster) and not approach.complete(roster)
    assert search_open(MarkerApproach(0), roster)
    assert search_open(approach, dict(list(roster.items())[:2]))


def test_unconfirmed_bearing_cannot_cancel_after_third_registration():
    ids = EVIDENCE['registered_ids']
    owner=NS(targets=dict.fromkeys(ids), approach=MarkerApproach(3),
             get_clock=lambda:NS(now=lambda:NS(nanoseconds=414_000_000_000)))
    cue=dict(id=EVIDENCE['later_focus'][0]['id'],source='native_without_range')
    Mission.on_marker_bearing(owner, NS(data=json.dumps(cue)))


def test_completed_roster_does_not_defer_an_unconfirmed_hint():
    owner=NS(state='running',kind='nav',goal_handle=True,pending=False,cancel_reason='',
             targets=dict.fromkeys(EVIDENCE['registered_ids']), approach=MarkerApproach(3))
    assert not Mission.interrupt_for_hint(owner,[736],deferred=True)


def test_r2_stale_stationary_view_can_move_or_accept_new_pixels():
    focus=MarkerFocus()
    if not hasattr(focus,'stationary_views'):
        pytest.skip('Applies to 73.2')
    rows=EVIDENCE['stale_views']
    prior, repeated=rows[:2]
    ident=prior['id']
    robot=np.array(prior['goal'][:2])
    origin=robot-np.array([4.,4.])
    heading=prior['goal'][2]
    # Unknown free-space geometry is irrelevant to the no-op. Use a clear local patch.
    data=np.full((90,90),100,dtype=np.int8)
    for point in np.linspace(robot, prior['point'], 200):
        x,y=np.floor((point-origin)/.1).astype(int)
        data[y-1:y+2,x-1:x+2]=0
    def observe(stamp):
        focus.observe(dict(id=ident,map_point=prior['point'],observation_frame='map',
                           stamp=stamp,provisional=True),prior['observer'],stamp)
    def select(point=robot, yaw=heading):
        return focus.choose(data,.1,origin,point,yaw,[],{},repeated['stamp'])
    observe(50.)
    assert select()['stationary']
    focus.dispatched(dict(x=robot[0],y=robot[1],yaw=heading,focus_id=ident,stationary=True),prior['stamp'])
    result=select()
    assert result is None or not result.get('stationary')
    assert math.dist(robot, repeated['goal'][:2]) < .01
    observe(repeated['stamp']-.1)
    assert select()['stationary']
