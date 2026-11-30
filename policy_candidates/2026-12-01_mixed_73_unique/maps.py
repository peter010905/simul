"""Dashboard-only top-down collision geometry from the original Gazebo SDF."""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def pose(el):
    a=list(map(float,(el.findtext('pose') or '0 0 0 0 0 0').split()))
    return (a[0],a[1],a[5])


def compose(parent,local):
    x,y,yaw=parent
    u,v,angle=local
    return (x+math.cos(yaw)*u-math.sin(yaw)*v,y+math.sin(yaw)*u+math.cos(yaw)*v,yaw+angle)


def render_data(root):
    geometry=[]
    for model in ET.parse(root/'world/osp_studio.sdf').findall('.//world/model'):
        name=model.get('name')
        if name in ('floor','demo_floor_finish','follower') or name.startswith('target_'):
            continue
        for link in model.findall('link'):
            local=compose(pose(model),pose(link))
            for col in link.findall('collision'):
                box=col.findtext('geometry/box/size')
                radius=col.findtext('geometry/cylinder/radius')
                if box:
                    size=list(map(float,box.split()[:2]))
                elif radius:
                    size=[float(radius)*2]*2
                else:
                    continue
                kind='wall' if name=='slam_room' else 'chair' if name=='chair_clusters' else 'box' if name.startswith('movable_') else 'furniture'
                vals=(*compose(local,pose(col)),*size)
                geometry.append([kind,*[round(v,3) for v in vals],bool(radius)])
    doc=json.loads((root/'scene.json').read_text())
    return dict(geometry=geometry,targets=[[t['id'],t['x'],t['y']] for t in doc['targets']])


if __name__=='__main__':
    fixtures,out=map(Path,sys.argv[1:3])
    out.mkdir(parents=True,exist_ok=True)
    for root in fixtures.glob('seed-*'):
        (out/(root.name+'.json')).write_text(json.dumps(render_data(root),separators=(',',':')))
