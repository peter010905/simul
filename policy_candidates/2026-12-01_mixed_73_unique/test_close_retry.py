import math
import numpy as np
from osp_mission._r32_navigation_core import Grid
from osp_mission.marker_approach import MarkerApproach


def test_recovery_offers_one_new_connected_print_view_before_cooldown():
    cells=np.zeros((80,110),dtype=np.int8)
    grid=Grid(cells,.05,(0.,0.,0.))
    pose=(4.05,1.75,math.pi)
    safe,dist=grid.reachable(pose[:2],.32)
    targets={2:np.array((2.,1.75)),6:np.array((1.,.8)),8:np.array((1.,3.))}
    a=MarkerApproach(3)
    a.reconcile_targets(targets)
    a.hints[2]=dict(point=targets[2],observer=np.array(pose[:2]),stamp=388.)
    def pick(at,veto=lambda _:False,nav=None):
        return a.routed_approach(grid,grid,safe,safe if nav is None else nav,dist,pose,targets,at,150.,veto)
    first=pick(389.8)
    assert first['approach_id']==2
    a.dispatched(first,389.8)
    for status,reason in ((4,''),(5,'nav2_unavailable'),(5,'marker_hint')):
        a.navigation_result(first,status,reason)
        assert pick(404.304) is None
    a.navigation_result(first,5,'no_progress_10s')
    assert pick(404.304,veto=lambda _:True) is None
    assert pick(404.304,nav=np.zeros_like(safe)) is None
    second=pick(404.304)
    assert second is not None and second['routed_offset']!=first['routed_offset']
    xy=lambda goal:(goal['x'],goal['y'])
    assert math.dist(xy(first),xy(second))>=.35 and math.dist(xy(second),targets[2])<=1.25+1e-8
    assert not a.complete(targets)
    a.dispatched(second,404.304)
    a.navigation_result(second,6,'')
    assert pick(425.) is None
    a.reconcile_targets({})
    assert not a.failed_close_view
