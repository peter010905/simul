"""Evaluator-only geometric sanity check for each frozen task. No navigation-policy inputs."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy import ndimage

from maps import compose, pose

RES=.05
LOW=np.array([-14.,-7.5])


def pixel(xy):
    return np.floor((xy-LOW)/RES).astype(int)


def layers(root):
    travel=np.zeros((300,560),np.uint8)
    sight=travel.copy()
    for m in ET.parse(root/'world/osp_studio.sdf').findall('.//world/model'):
        name=m.get('name')
        if name in ('floor','demo_floor_finish','follower') or name.startswith('target_'):
            continue
        for link in m.findall('link'):
            local=compose(pose(m),pose(link))
            for col in link.findall('collision'):
                size=col.findtext('geometry/box/size')
                radius=col.findtext('geometry/cylinder/radius')
                if not (size or radius):
                    continue
                x,y,a=compose(local,pose(col))
                mid_z=sum(float((n.findtext('pose') or '0 0 0').split()[2]) for n in (m,link,col))
                if size:
                    w,h,d=map(float,size.split())
                    c,s=math.cos(a),math.sin(a)
                    corners=np.array([[-w,-h],[-w,h],[w,h],[w,-h]])/2 @ np.array([[c,s],[-s,c]])+[x,y]
                else:
                    d=float(col.findtext('geometry/cylinder/length'))
                lo,hi=mid_z-d/2,mid_z+d/2
                for grid,draw in ((travel,(lo<=.50 or name=='demo_furniture') and hi>.02),
                                  (sight,lo<=.40 and hi>=.25)):
                    if not draw:
                        continue
                    if size:
                        cv2.fillConvexPoly(grid,pixel(corners).astype('int32'),1)
                    else:
                        cv2.circle(grid,tuple(pixel(np.array([x,y]))),math.ceil(float(radius)/RES),1,-1)
    return travel,sight


def audit(root):
    travel,occluded=layers(root)
    clearance=ndimage.distance_transform_edt(~travel.astype(bool))*RES
    labels,_=ndimage.label(clearance>=.24)
    d=json.loads((root/'scene.json').read_text())
    start=d['robot_spawn']
    x,y=pixel(np.array([start['x'],start['y']]))
    connected=labels[y,x]
    result={}
    for t in d['targets']:
        target=np.array([t['x'],t['y']])
        n=np.array([math.cos(t['yaw']),math.sin(t['yaw'])])
        side=np.array([-n[1],n[0]])
        count=0
        for dist in (.8,1.,1.2,1.4):
            for shift in (0.,-.2,.2,-.4,.4):
                view=target+dist*n+shift*side
                u,v=pixel(view)
                if not connected or labels[v,u]!=connected or np.linalg.norm(view-target)>1.5:
                    continue
                ray=pixel(np.linspace(view,target+.10*n,75))
                if not occluded[ray[:,1],ray[:,0]].any():
                    count+=1
        result[str(t['id'])]=count
    return dict(seed=d['seed'],views=result,all_have_view=all(result.values()))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('fixtures',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    results=[audit(r) for r in sorted(a.fixtures.glob('seed-*'))]
    a.output.write_text(json.dumps(results,indent=2)+'\n')
    print(len(results),sum(r['all_have_view'] for r in results),[r['seed'] for r in results if not r['all_have_view']])
