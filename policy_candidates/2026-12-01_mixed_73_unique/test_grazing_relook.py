import math

import numpy as np
import pytest

from osp_mission import grazing_relook
from osp_mission._r32_navigation_core import Grid
from osp_mission.bearing_advance import BearingAdvance


@pytest.fixture
def compact(monkeypatch):
    grid = Grid(np.zeros((120,120), np.int8), .05, (0., 0., 0.))
    grid.cells[40:56, 40:56] = 100
    center = np.array([2.4, 2.4])
    normals = np.array([[1.,0.], [-1.,0.], [0.,1.], [0.,-1.]])
    measured = [(center, [(center+.4*n,n) for n in normals])]
    monkeypatch.setattr(grazing_relook,'local_boxes',lambda *_:measured)
    axis = np.array([.25, math.sqrt(1.-.25**2)])
    observer = np.array([2., 2.4])-1.55*axis
    pose = (*observer, math.atan2(axis[1],axis[0]))
    safe, routes = grid.reachable(observer,.32)
    return grid, safe, routes, pose, axis, observer


def test_grazing_tiny_strong_uses_measured_face_once(compact):
    grid,safe,routes,pose,axis,observer = compact
    a = BearingAdvance()
    for stamp in (1.,1.1):
        a.observe(dict(id=28, stamp=stamp, yaw_odom=pose[2], pixels=6.,
                       origin_odom=observer, verified=True), stamp)
    def choose(known=(), veto=lambda _:False):
        return a.choose(grid, grid, safe, safe, routes, pose, (0.,0.,0.), set(known),
                        1.2, 500., veto, expected_count=3)
    assert choose([28]) is None and choose(veto=lambda _:True) is None
    goal=choose()
    assert goal['bearing_face_normal']==[-1.,0.] and goal['x']<1.3
    assert goal['bearing_advance_id']==28 and goal['bearing_tier']=='strong'
    assert abs(goal['yaw'])<.25 and goal['distance']<=4.
    a.dispatched(goal)
    assert choose() is None and len(a.tiny_angles)==1


def test_grazing_view_requires_measured_clear_ray_and_connected_goal(compact):
    grid,safe,routes,pose,axis,observer=compact
    def select(nav,walk):
        return grazing_relook.normal_view(grid,grid,safe,nav,walk,pose,observer,axis,500.,{},lambda _:False)
    assert select(np.zeros_like(safe),routes) is None
    assert select(safe,np.full_like(routes,np.inf)) is None
    assert grazing_relook.oblique_face(grid,np.array([1.,2.4]),np.array([1.,0.]),pose) is None
    midpoint=grid.index(*(observer+.7*axis))
    r,c=midpoint
    for value in (-1,100):
        grid.cells[r-1:r+2,c-1:c+2]=value
        assert select(safe,routes) is None


def test_uncertain_and_soft_cue_do_not_acquire_face(compact,monkeypatch):
    grid,safe,routes,pose,axis,observer=compact
    a=BearingAdvance()
    for stamp in (1.,1.1,1.2):
        a.observe(dict(id=11, stamp=stamp, yaw_odom=pose[2], pixels=7., origin_odom=observer,
                       verified=False, weak_quality=True),stamp)
    goal=a.choose(grid,grid,safe,safe,routes,pose,(0.,0.,0.),set(),1.2,500.,lambda _:False)
    assert goal is None or 'bearing_face_map' not in goal
    monkeypatch.setattr(grazing_relook,'local_boxes',lambda *_:[])
    assert grazing_relook.oblique_face(grid,observer,axis,pose) is None
