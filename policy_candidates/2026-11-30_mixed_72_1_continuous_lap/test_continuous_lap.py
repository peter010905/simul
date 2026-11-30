import math
import numpy as np
import pytest

from osp_mission._r32_navigation_core import Grid
from osp_mission.dwell_peek import DwellPeek
from osp_mission.live_obstacles import LiveObjects, leg_proximity_limit
from osp_mission.wall_coverage_map import WallCoverageMap
from osp_mission.wall_lap import ContinuousWallLap


def test_diagonal_staircase_with_free_side_and_rotated_origin():
    g=Grid(np.full((130,150),-1,np.int8),.05,(-3.,-2.,.31))
    theta=math.radians(16)
    for col in range(20,109):
        row=round(25+(col-20)*math.tan(theta))
        g.cells[row,col]=100
        g.cells[row+1:,col]=0
    wall=WallCoverageMap()
    wall.update(g,LiveObjects(g))
    target=np.array([-math.sin(theta+.31),math.cos(theta+.31)])
    assert len(wall.keys)>=14
    assert np.degrees(np.arccos(np.clip(wall.normals@target,-1.,1.))).max()<=5.


def test_arrival_exclusion_survives_map_update_and_releases_at_fallback():
    w=WallCoverageMap()
    w.xyz=np.array([[0.,0.],[1.19,0.],[1.21,0.],[0.,0.]])
    w.normals=np.array([[1.,0.],[1.,1.],[1.,0.],[0.,1.]])
    w.normals/=np.linalg.norm(w.normals,axis=1)[:,None]
    w.keys=list(range(4))
    assert w.eligible().all()
    goal=dict(surface_map=[0.,0.],wall_normal=[1.,0.])
    w.arrived(goal)
    assert w.eligible().tolist()==[False,False,True,True]
    w.xyz[1,0]=1.18
    w.keys[1]=12
    assert not w.eligible()[1]
    w.fallback=True
    assert w.eligible().all()
    w.arrived(goal)
    assert not w.eligible()[1]


def test_only_contiguous_one_metre_faces_generate_service():
    w=WallCoverageMap()
    for count in (3,4):
        w.xyz=np.column_stack((np.arange(count)*.25,np.zeros(count)))
        w.normals=np.repeat([[0.,1.]],count,axis=0)
        w.owners=np.ones(count)
        w.keys=[(i,0,2) for i in range(count)]
        w.neighbors=[[j for j in range(count) if abs(i-j)<=1] for i in range(count)]
        assert len(list(w.clusters()))==int(count==4)
    w.attempts=[(np.array([0.,0.]),np.array([0.,1.]))]
    assert not list(w.clusters())


def test_early_seen_exposure_survives_handover_until_close_rescan():
    w=WallCoverageMap()
    w.xyz=np.array([[2.59,0.]])
    w.keys=[(10,0,4)]
    w.normals=np.array([[-1.,0.]])
    g=Grid(np.zeros((200,200),np.int8),.05,(-4.,-4.,0.))
    w.early=True
    yaw=math.radians(54)
    w.observe(1.,(0.,0.,yaw),2.,.501,g)
    assert not w.seen
    w.observe(2.,(0.,0.,yaw),2.,.5,g)
    w.early=False
    assert not w.eligible()[0]
    w.fallback=True;w.max_dist=1.4
    assert w.eligible()[0]


def test_lap_arrival_dwell_and_cue_peek_are_separate():
    d=DwellPeek()
    lap=dict(wall_lap=True)
    d.arrive(lap,1.,10.)
    assert d.phase=='idle'
    d.arrive(lap,1.,6.5)
    assert d.tick(1.39)==0.
    assert d.tick(1.4) is None
    d.arrive(dict(face_inspection=True),2.,10.)
    assert d.tick(4.) is None
    d.arrive(dict(white_leg=True),5.,10.)
    assert d.tick(7.)==pytest.approx(-math.radians(18))


def test_lap_deadline_and_leg_cap_boundaries():
    lap=ContinuousWallLap()
    lap.expire(179.99,600)
    assert lap.phase=='perimeter'
    lap.expire(180,600)
    assert lap.phase=='interior'
    assert leg_proximity_limit(np.array([[.279,0.]]),(0.,0.))==50.
    assert leg_proximity_limit(np.array([[.28,0.]]),(0.,0.))==0.
    assert leg_proximity_limit(np.empty((0,2)),(0.,0.))==0.
