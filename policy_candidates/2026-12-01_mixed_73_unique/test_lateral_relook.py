import numpy as np
from osp_mission._r32_navigation_core import Grid
from osp_mission.bearing_advance import BearingAdvance


def test_missed_strong_gets_one_side_view_within_existing_budget():
    grid=Grid(np.zeros((80,100),np.int8),.05,(0.,0.,0.))
    pose=(2.,2.,0.)
    safe,dist=grid.reachable(pose[:2],.32)
    a=BearingAdvance()
    original=dict(x=2.,y=2.,yaw=0.,bearing_tier='strong',bearing_advance_id=12,
                  bearing_origin=(1.,2.),bearing_view_odom=(2.,2.),bearing_yaw=0.,
                  bearing_pixels=14.,bearing_stamp=12.,face_inspection=True)
    a.dispatched(original)
    def pick(now=26.,veto=lambda _:False,ids=(),nav=None):
        return a.choose(grid,grid,safe,safe if nav is None else nav,dist,pose,(0.,0.,0.),set(ids),
                        now,500.,veto,expected_count=3)
    assert pick() is None
    a.missed(dict(original,bearing_tier='soft'),25.)
    assert pick() is None
    a.missed(original,25.)
    assert pick(34.) is None
    assert pick(ids=[12]) is None
    assert pick(nav=np.zeros_like(safe)) is None
    assert pick(veto=lambda _:True) is None
    side=pick()
    assert side['bearing_tier']=='strong_side' and abs(side['y']-2.)>=.5
    assert side['bearing_attempt_number']==2 and side['distance']<=2.
    a.dispatched(side)
    a.missed(side,28.)
    assert pick(29.) is None and len(a.attempts)==2
