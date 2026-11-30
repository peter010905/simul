"""Run with WALL_3701_AUDIT pointing to the independent recorded seed 3701 episode."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from osp_mission._r32_navigation_core import Grid
from osp_mission.live_obstacles import LiveObjects
from osp_mission.wall_coverage_map import WallCoverageMap,fitted_faces


def audit(root):
    if json.loads((root/'scene.json').read_text())['seed']!=3701:
        raise ValueError('Expected seed 3701 evaluator data')
    surface=ET.parse(root/'world/osp_studio.sdf').find(".//model[@name='slam_room']/link/collision[@name='wall_26_collision']")
    sx,sy,_,_,_,angle=map(float,surface.findtext('pose').split())
    width,depth,_=map(float,surface.findtext('geometry/box/size').split())
    assert angle==0 and width==3.65
    y=sy-depth/2
    headings=np.genfromtxt(root/'headings.csv',delimiter=',',skip_header=1)
    files=sorted((root/'native/policy_decisions').glob('*.npz'))
    local=[];world=[]
    for f in files:
        with np.load(f) as z:
            t=float(z['elapsed'])
            local.append(z['robot']);world.append([np.interp(t,headings[:,0],headings[:,j]) for j in (1,2)])
    local,world=map(np.array,(local,world))
    a=local-local.mean(axis=0);b=world-world.mean(axis=0)
    u,_,vt=np.linalg.svd(a.T@b);r=u@vt
    assert np.linalg.det(r)>.99 and np.linalg.norm(a@r-b,axis=1).max()<.03
    result=dict(snapshots=len(files),raw_cells=0,coverage_cells=0,max_raw_degrees=0.,max_bin_degrees=0.)
    extent=set()
    for f in files:
        with np.load(f) as z:
            grid=Grid(z['data'],float(z['resolution']),(*z['origin'],0.))
        objects=LiveObjects(grid);w=WallCoverageMap();w.update(grid,objects)
        points,normals,_=fitted_faces(grid,objects)
        for raw,xy,n in ((True,points,normals),(False,w.xyz,w.normals)):
            xy=(xy-local.mean(0))@r+world.mean(0)
            selected=(abs(xy[:,0]-sx)<=width/2) & (abs(xy[:,1]-y)<=.06)
            if not selected.any():
                continue
            errors=np.degrees(np.arccos(np.clip(-(n[selected]@r)[:,1],-1,1)))
            key='max_raw_degrees' if raw else 'max_bin_degrees'
            result['raw_cells' if raw else 'coverage_cells']+=int(selected.sum())
            result[key]=max(result[key],float(errors.max()))
            if raw:
                extent.update(np.floor((xy[selected,0]-sx+width/2)/.25).astype(int))
    result['segments_covered']=len(extent)
    assert result['segments_covered']==math.ceil(width/.25)
    return result


@pytest.mark.skipif('WALL_3701_AUDIT' not in os.environ,reason='requires the recorded independent episode')
def test_all_recorded_north_wall_normals():
    result=audit(Path(os.environ['WALL_3701_AUDIT']))
    assert result['coverage_cells']>0 and result['raw_cells']>0
    assert result['max_raw_degrees']<=5. and result['max_bin_degrees']<=5.
