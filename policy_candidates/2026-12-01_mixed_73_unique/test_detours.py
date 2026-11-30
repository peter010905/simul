import math
from types import SimpleNamespace as NS
import numpy as np

from osp_mission.wall_bearings import WallBearings


def test_distant_anonymous_revisit_requires_new_area_or_late_phase():
    cue=WallBearings()
    wall=(4.,0.)
    for stamp in (1.,1.15,1.30):
        cue.observe(stamp,stamp,(0.,0.),0.,8.,structured=True)
    grid=NS(line_clear=lambda *args:True)
    g=dict(surface_odom=wall,surface_map=wall,wall_path_m=7.9,x=3.,y=0.)
    def select(time_left):
        return cue.choose([(g['wall_path_m'],g)],grid,(0.,0.,0.),[(4.,.94)],2.,time_left,(180.,1.),.26)
    assert select(450.)['weak_wall']
    cue.verified_positions=[(4.,.94)]
    assert select(450.) is None and cue.deferred_known_wall==1
    assert not cue.tried
    assert select(160.)['weak_wall']
    g['wall_path_m']=2.
    assert select(450.)['weak_wall']


def test_compact_object_continuation_needs_arrival_and_safe_new_side():
    from osp_mission.adjacent_face import AdjacentFace
    from osp_mission.box_orbit import BoxOrbit
    from osp_mission._r32_navigation_core import Grid
    from osp_mission.live_obstacles import LiveObjects
    from scipy.ndimage import distance_transform_edt
    cells=np.zeros((120,120),np.int8)
    cells[48:64,48:64]=100
    cells[5:9,5:9]=100
    grid=Grid(cells,.05,(0.,0.,0.))
    objects=LiveObjects(grid)
    assert objects.compact_surface((.35,.35)) is None
    pose=(1.55,2.8,0.)
    free,dist=grid.reachable(pose[:2],.32)
    clearance=distance_transform_edt(cells==0)*.05
    c=AdjacentFace()
    def pick(known=(),veto=lambda _:False):
        return c.choose(objects,BoxOrbit(),known,grid,grid,free,dist,clearance,(0.,0.,0.),veto,pose,100.)
    assert pick() is None
    c.arrived(dict(r32_kind='interior_surface',surface_odom=(2.39,2.79)),99.)
    assert pick(veto=lambda _:True) is None
    assert pick(known=[(3.17,2.81)]) is None
    goal=pick()
    assert goal['adjacent_face'] and goal['route_m']<=4.5 and goal['x']>2.3
    c.dispatched(goal)
    assert pick() is None
    c.arrived(dict(r32_kind='interior_surface',surface_odom=(2.39,2.79)),99.)
    assert pick() is None
