"""Compare an observed bumper position with the collision geometry used by Gazebo."""
import math
import xml.etree.ElementTree as ET

import numpy as np

from maps import compose, pose


def contacts(fixture, headings, events, start):
    hits=[e['sim']-start for e in events if e['event']=='bumper']
    if not hits:
        return []
    surfaces=[]
    for model in ET.parse(fixture/'world/osp_studio.sdf').findall('.//world/model'):
        if model.get('name') in ('floor','demo_floor_finish','follower'):
            continue
        for link in model.findall('link'):
            local=compose(pose(model),pose(link))
            for shape in link.findall('collision'):
                box=shape.findtext('geometry/box/size')
                radius=shape.findtext('geometry/cylinder/radius')
                if not (box or radius):
                    continue
                x,y,theta=compose(local,pose(shape))
                z=sum(float((part.findtext('pose') or '0 0 0').split()[2]) for part in (model,link,shape))
                if box:
                    w,h,height=map(float,box.split())
                else:
                    w=h=2*float(radius)
                    height=float(shape.findtext('geometry/cylinder/length'))
                if z-height/2>.45 or z+height/2<.005:
                    continue
                surfaces.append((model.get('name'),shape.get('name'),x,y,theta,w,h,z+height/2,bool(radius)))
    result=[]
    for elapsed in hits:
        robot=headings[np.argmin(np.abs(headings[:,0]-elapsed))]
        if abs(robot[0]-elapsed)>.15:
            continue
        distances=[]
        for model,name,x,y,theta,w,h,top,cylinder in surfaces:
            dx,dy=robot[1]-x,robot[2]-y
            c,s=math.cos(theta),math.sin(theta)
            distance=(max(0.,math.hypot(dx,dy)-w/2) if cylinder else
                      math.hypot(max(0.,abs(c*dx+s*dy)-w/2),max(0.,abs(-s*dx+c*dy)-h/2)))
            distances.append((distance,model,name,top))
        nearest=[dict(model=m,shape=n,center_to_surface_m=round(d,4),top_m=round(z,3))
                 for d,m,n,z in sorted(distances)[:3]]
        result.append(dict(elapsed_s=round(elapsed,3),pose_sample_s=round(float(robot[0]),3),
                           world=robot[1:4].round(4).tolist(),nearest_static_geometry=nearest))
    return result
