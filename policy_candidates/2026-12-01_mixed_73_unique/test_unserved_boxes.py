import numpy as np

from osp_mission._r32_navigation_core import Grid, connected_nav_cells
from osp_mission.adaptive_faces import clearance_grid
from osp_mission.box_orbit import to_odom
from osp_mission.live_obstacles import LiveObjects
from osp_mission.unserved_boxes import UnservedBoxes


def recorded_grid():
    cells=np.zeros((120,120),np.int8)
    cells[54:67,54:67]=100
    return Grid(cells,.05,(0.,0.,0.))


def example():
    grid=recorded_grid()
    objects=LiveObjects(grid)
    center=next(iter(objects.compact_centers.values()))
    pose=(1.5,3.,0.)
    transform=(10.,2.,.3)
    safe,routes=grid.reachable(pose[:2],.32)
    viewed=np.zeros((4,*safe.shape),bool)
    gate=UnservedBoxes()
    def ask(t=220., veto=lambda g:False, known=(), path=routes):
        return gate.choose(objects,grid,grid,connected_nav_cells(grid,pose),path,clearance_grid(grid),
                           viewed,pose,transform,known,t,600.-t,veto)
    def see(t,pose_xy,ids=(11,)):
        gate.observe([(center,[])],(*pose_xy,0.),transform,t,ids)
    return gate,ask,see,grid,center,transform


def test_distinct_pose_and_time_eligible_only_after_registration_hold():
    state,ask,see,*_=example()
    see(150.,(1.,2.))
    see(161.,(1.1,2.))
    assert ask() is None
    see(168.,(1.8,2.))
    assert ask(179.) is None
    assert ask(201.)['box_view_scope']=='unserved_fitted_box'
    see(202.,(1.8,2.),(11,12))
    assert ask(230.) is None
    assert ask(238.) is not None


def test_obstacle_and_prior_dispatch_checks_then_one_attempt_per_box():
    state,ask,see,grid,center,tf=example()
    see(100.,(1.,2.))
    see(120.,(2.,2.))
    assert ask(veto=lambda _:True) is None
    assert ask(path=np.full(grid.cells.shape,np.inf)) is None
    face=grid.world(60,54)
    assert ask(known=[face]) is None
    goal=ask()
    state.dispatched(goal,220.)
    assert ask(300.) is None
    assert state.attempts==[tuple(to_odom(center,tf))]
    assert len(state.surfaces)==1


def test_skip_a_served_component_and_preserve_box_if_no_goal_was_issued():
    state,ask,see,grid,_,tf=example()
    see(60.,(1.,2.))
    see(65.,(2.,2.))
    untouched=ask()
    assert untouched is not None and ask() is not None
    surface=to_odom(grid.world(60,54),tf)
    state.dispatched(dict(r32_kind='wall_surface',surface_odom=surface),190.)
    assert ask() is not None
    state.dispatched(dict(r32_kind='interior_surface',surface_odom=surface),191.)
    assert ask() is None and not state.attempts


def test_camera_fit_cache_uses_one_fit_per_distinct_accepted_exposure(monkeypatch):
    from osp_mission import two_views
    calls=[]
    def fit(grid,pose):
        calls.append(tuple(pose))
        return []
    monkeypatch.setattr(two_views,'local_boxes',fit)
    camera=two_views.TwoViews()
    pose=(1.,2.,.3)
    tf=(10.,-3.,.2)
    camera.observe(None,pose,np.empty((0,2)),tf,30.,1.)
    camera.observe(None,(1.1,2.,.3),np.empty((0,2)),tf,30.1,1.)
    assert camera.last_fitted_sample==(30.,[],pose,tf)
    assert calls==[pose]
