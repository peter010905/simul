"""Evaluator-side map geometry and image-synchronized ground-truth pose."""
from bisect import bisect_left
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def pose(node):
    x,y,z,roll,pitch,yaw = map(float,node.findtext('pose','0 0 0 0 0 0').split())
    if abs(roll)+abs(pitch)>1e-6:
        raise ValueError('Expected a horizontal fixture collision')
    return x,y,z,yaw


def compose(a,b):
    c,s = math.cos(a[3]),math.sin(a[3])
    return a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1], a[2]+b[2], a[3]+b[3]


def geometry(world,scene):
    shapes = []
    for model in ET.parse(world).findall('.//world/model'):
        name = model.get('name')
        if name in ('floor','demo_floor_finish'):
            continue
        for link in model.findall('link'):
            origin = compose(pose(model),pose(link))
            for body in link.findall('collision'):
                x,y,z,a = compose(origin,pose(body))
                box=body.findtext('geometry/box/size')
                radius=body.findtext('geometry/cylinder/radius')
                if box:
                    w,h,height=map(float,box.split())
                elif radius:
                    w=h=2*float(radius)
                    height=float(body.findtext('geometry/cylinder/length'))
                else:
                    raise ValueError(f'Unknown fixture geometry in {body.get("name")}')
                label=body.get('name','')
                kind = ('wall' if name=='slam_room' and label.startswith(('wall_','glass_')) else
                        'chair' if name=='chair_clusters' or 'chair' in label else
                        'table' if name=='demo_furniture' else 'object')
                shapes.append([kind,x,y,w,h,a,bool(radius),z-height/2,z+height/2])
    walls=[s for s in shapes if s[0]=='wall']
    extent=[min(s[1]-s[3]/2 for s in walls),max(s[1]+s[3]/2 for s in walls),
            min(s[2]-s[4]/2 for s in walls),max(s[2]+s[4]/2 for s in walls)]
    return dict(shapes=shapes,bounds=extent,markers=json.loads(scene.read_text())['targets'],
                world_sha256=hashlib.sha256(world.read_bytes()).hexdigest())


def recent_rows(path, count):
    """Read complete recent CSV rows, even if the writer is part-way through a flush."""
    if not path.exists():
        return []
    with path.open('rb') as stream:
        length=stream.seek(0,2)
        start=max(0,length-65536)
        stream.seek(start)
        stream.readline()  # discard the header or partial first line
        chunk=stream.read()
    rows=[]
    for line in chunk.splitlines(keepends=True):
        if not line.endswith(b'\n'):
            continue
        values=line.rstrip().split(b',')
        if len(values)==count:
            try:
                rows.append(tuple(map(float,values)))
            except ValueError:
                continue
    return rows


def camera_sample(root):
    poses=recent_rows(root/'headings.csv',4)
    frames=recent_rows(root/'frames.csv',2)
    if not frames or not poses:
        return None
    times=[p[0] for p in poses]
    for frame,t in reversed(frames):
        if t>times[-1] or t<times[0]:
            continue
        hi=min(bisect_left(times,t),len(times)-1)
        lo=max(0,hi-1)
        a,b=poses[lo],poses[hi]
        if b[0]-a[0]>1.:
            continue
        f=(t-a[0])/(b[0]-a[0]) if b[0]>a[0] else 0.
        jpg=root/'camera'/f'{int(frame):05d}.jpg'
        if not jpg.exists():
            continue
        rgb=jpg.read_bytes()
        if not rgb.endswith(b'\xff\xd9'):
            continue
        return int(frame),rgb,dict(t=t,x=a[1]+f*(b[1]-a[1]),y=a[2]+f*(b[2]-a[2]),
                                   yaw=a[3]+f*math.remainder(b[3]-a[3],2*math.pi))
    return None
