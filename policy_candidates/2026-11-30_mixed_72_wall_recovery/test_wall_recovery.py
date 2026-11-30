"""Policy tests against the installed candidate. Units are metres, radians and exposure seconds."""
import math
from unittest.mock import patch

import cv2
import numpy as np
import pytest
from scipy import ndimage

from osp_mission._r32_navigation_core import Grid
from osp_mission.bearing_advance import BearingAdvance
from osp_mission.box_orbit import BoxOrbit
from osp_mission.dwell_peek import DwellPeek, ExposureMotion, recovery_due
from osp_mission.live_obstacles import LiveObjects, ThinMemory
from osp_mission.marker_pair import decode
from osp_mission.relook_timing import ExposureRate, cue_window, normalized_edge
from osp_mission.wall_coverage_map import WallCoverageMap, CoverageLap


def cue(state, ident, t, angle, verified=True, origin=(0.,0.), fps=5.):
    return state.observe(dict(id=ident,stamp=t,origin_odom=origin,yaw_odom=angle,
                              pixels=6.,verified=verified,fps=fps),t)


def free_grid(size=140):
    return Grid(np.zeros((size,size),np.int8),.05,(-size*.025,-size*.025,0.))


def pick(state, t, grid=None):
    grid = grid or free_grid()
    free = grid.cells == 0
    return state.choose(grid,grid,free,free,np.where(free,1.,np.inf),
                        (0.,0.,0.),(0.,0.,0.),set(),t,160.,lambda g:False)


def test_one_tiny_per_id_plus_mission_budget_and_circular_heading_exclusion():
    state = BearingAdvance()
    for i, yaw in enumerate((math.pi-.03,-math.pi+.03,.2,1.,-1.,1.55)):
        t = i+1.
        cue(state,i,t,yaw)
        cue(state,i,t+.2,yaw)
        g = pick(state,t+.2)
        if i in (1,5):
            assert g is None
        else:
            assert g['bearing_advance_id'] == i
            state.dispatched(g)
            assert pick(state,t+.2) is None


def test_soft_budget_archive_and_duplicate_frame():
    state = BearingAdvance(soft_limit=1)
    assert cue(state,22,10.,.3,False) is None
    assert cue(state,22,10.,.3,False) is None
    assert cue(state,22,10.5,.32,False) is None
    assert len(state.archive)==1
    assert cue(state,22,11.05,.31,False)=='soft'
    state.dispatched(pick(state,11.05))
    for t in (12.,12.2,12.4):
        cue(state,33,t,1.,False)
    assert pick(state,12.4) is None
    grid = free_grid()
    grid.cells[:,grid.index(2.,0.)[1]] = 100
    state.fallback=True
    g=pick(state,100.,grid)
    assert g['bearing_tier']=='archive'
    assert math.dist((g['x'],g['y']),g['archive_surface'])<=1.5
    state.checked.update(state.archive)
    assert pick(state,100.,grid) is None


def test_low_rate_motion_wrap_and_inconsistent_bearings():
    rate=ExposureRate()
    for t in np.arange(0,3,.22): rate.observe(t)
    assert cue_window(rate.fps)==pytest.approx(1.21)
    a=BearingAdvance()
    cue(a,2,1.,math.pi-.02,fps=rate.fps)
    assert cue(a,2,2.19,-math.pi+.02,origin=(.32,0),fps=rate.fps)=='strong'
    b=BearingAdvance()
    cue(b,2,1.,.0,fps=10.)
    assert cue(b,2,2.19,.0,origin=(.32,0),fps=10.) is None
    for t, angle in [(3.,1.),(3.15,1.09),(3.5,.96)]:
        assert cue(b,3,t,angle,False) is None


@pytest.mark.parametrize('width,height,scales',[(250,250,2),(640,480,2),(1280,720,1)])
def test_decode_scale_and_raw_only_soft_quads(width,height,scales):
    edge=6*width/250
    assert normalized_edge(edge,width)==pytest.approx(6.)
    q=np.float32([[[40,40],[40+edge,40],[40+edge,40+edge],[40,40+edge]]])
    with patch.object(cv2.aruco,'detectMarkers',side_effect=[([q],np.array([[17]]),[])]+[([],None,[])]*(scales-1)) as detect, patch('osp_mission.marker_pair.printed_pattern_matches',return_value=False):
        cues=[]
        _, ids=decode(np.full((height,width),155,np.uint8),None,cue_rows=cues)
        assert detect.call_count==scales and ids is None
        assert len(cues)==1 and cues[0][2]==pytest.approx(6.) and not cues[0][3]


def test_chairs_legs_and_chair_removal():
    g=free_grid()
    c=LiveObjects(g)
    assert not c.virtual.any()
    g.cells[20,20:105]=100
    g.cells[60,26:100:24]=100
    c=LiveObjects(g)
    assert c.legs.sum()==4 and not c.virtual.any() and c.surface[20,60]
    for r in (75,81):
        for col in (55,61):
            g.cells[r,col]=100
    c=LiveObjects(g)
    assert c.virtual[78,58]
    g.cells[70:90,:]=0
    assert not LiveObjects(g).virtual.any()


def test_scan_ttl_and_two_missing_nearby_scans():
    m=ThinMemory()
    m.update(1.,(0,0),[(.3,0),(1.,0)])
    m.update(1.2,(0,0),[])
    m.update(1.2,(0,0),[])
    assert len(m.rows)==2
    m.update(1.4,(0,0),[])
    assert len(m.rows)==1
    m.update(3.5,(0,0),[])
    assert not m.rows
    m=ThinMemory(0.)
    m.update(1.,(0,0),[(.1,.1)])
    assert not m.rows


def wall_scene():
    g=free_grid()
    g.cells[30,24:114]=100
    objects=LiveObjects(g)
    w=WallCoverageMap()
    w.update(g,objects)
    i=min((i for i,n in enumerate(w.normals) if n[1]>.95),key=lambda i:abs(w.xyz[i,0]))
    return g,w,objects,i


@pytest.mark.parametrize('distance,incidence,spin,occluded,success',[
    (1.8,0.,0.,False,True),(2.21,0.,0.,False,False),(1.8,46.,0.,False,False),
    (1.8,0.,.251,False,False),(1.8,0.,0.,True,False)])
def test_exposure_all_visibility_conditions(distance,incidence,spin,occluded,success):
    g,w,_,i=wall_scene()
    face=w.xyz[i]
    angle=math.atan2(*w.normals[i][::-1])+math.radians(incidence)
    xy=face+distance*np.array([math.cos(angle),math.sin(angle)])
    if occluded:
        r,c=g.index(*((xy+face)/2))
        g.cells[r-1:r+2,c-1:c+2]=100
    w.observe(1.,(*xy,angle+math.pi),1.2,spin,g)
    assert (w.keys[i] in w.seen)==success


def wall_goal(w,g,objects,t,veto=lambda goal:False):
    clearance=ndimage.distance_transform_edt(g.cells==0)*g.resolution
    reach,distance=g.reachable((0.,0.),.32)
    return w.choose(g,free_grid(),distance,clearance,(0.,0.,0.),t,veto,objects)


def test_alternate_viewpoint_no_premature_exit_and_240_cap():
    g,w,objects,_=wall_scene()
    first=wall_goal(w,g,objects,150.)
    assert first and w.perimeter
    xy=first['x'],first['y']
    alternative=wall_goal(w,g,objects,211.,lambda goal:math.dist((goal['x'],goal['y']),xy)<.15)
    assert alternative and w.perimeter
    CoverageLap(w).expire(240.,600.)
    assert not w.perimeter and w.reason=='240s'
    assert wall_goal(w,g,objects,241.) is not None


def test_85_percent_of_reachable_and_empty_continuation():
    g,w,objects,_=wall_scene()
    wall_goal(w,g,objects,20.)
    for k in list(w.reachable)[:math.ceil(.85*len(w.reachable))]:
        w.seen[k]=1.3
    wall_goal(w,g,objects,30.)
    assert w.coverage>=.85 and w.reason=='85_percent'
    g,w,objects,_=wall_scene()
    wall_goal(w,g,objects,10.,lambda goal:True)
    assert w.perimeter
    wall_goal(w,g,objects,15.,lambda goal:True)
    assert w.reason=='no_connected_waypoint'


def test_corner_keeps_distinct_unseen_side_and_close_rescan():
    g=free_grid()
    g.cells[35,30:105]=100
    g.cells[35:90,30]=100
    o=LiveObjects(g)
    w=WallCoverageMap()
    w.update(g,o)
    assert w.corner
    i=next(i for i in w.corner if any(abs(w.keys[j][2]-w.keys[i][2]) in (2,6) for j in w.neighbors[i]))
    w.dispatched(dict(wall_cell=w.keys[i],wall_side=True),12.)
    assert any(w.keys[i][2]!=k[2] for k in w.corner_queue)
    g,w,o,_=wall_scene()
    wall_goal(w,g,o,20.)
    for k in w.reachable:w.seen[k]=1.8
    w.max_dist=1.4
    w.fallback=True
    assert wall_goal(w,g,o,425.) is not None and w.coverage==0.


def test_dwell_holds_fresh_frames_and_completes_peeks():
    d=DwellPeek()
    d.arrive(dict(bearing_advance_id=4),2.,5.)
    assert not d.hit(4,1.9,(0.,0.))
    assert not d.hit(9,2.1,(0.,0.))
    d.frame(2.01,(0.,0.));d.frame(2.21,(0.,0.))
    assert d.tick(2.49)==0. and d.tick(2.51)==pytest.approx(-math.pi/10)
    d.spun(True,3.,5.)
    d.frame(3.1,(0.,0.));d.frame(3.3,(0.,0.))
    assert d.tick(3.36)==pytest.approx(math.pi/5)
    d.spun(True,4.,5.)
    assert d.hit(4,4.2,(.01,.02)) and d.phase=='idle'
    d=DwellPeek(enabled=False)
    d.arrive({},1.,10.)
    assert d.tick(3.) is None


def test_fallback_clock_and_motion_timestamp_matching():
    assert not recovery_due(419.99,2) and recovery_due(420.,2)
    assert not recovery_due(500.,3)
    h=ExposureMotion()
    h.add(1.,0.,.3)
    assert h.at(1.1)==(0.,.3) and math.isinf(h.at(2.)[1])
    b=BoxOrbit()
    item=b.box((1.,1.))
    item['bearings']=[0.,1.]
    item['distances']={0.:1.3,1.:2.}
    b.set_range(1.4)
    assert item['bearings']==[0.]
