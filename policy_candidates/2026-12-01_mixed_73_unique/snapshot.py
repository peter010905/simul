"""Fetch evaluator receipts and small live trajectory snapshots for the local dashboard."""
import csv
import json
import math
import zipfile
import numpy as np
from pathlib import Path
import sys

def last_json(path):
    if not path.is_file():
        return {}
    with path.open('rb') as f:
        f.seek(max(0,f.seek(0,2)-65536))
        for l in reversed(f.read().splitlines()):
            try:
                return json.loads(l)
            except (ValueError,UnicodeError):
                continue
    return {}


def decision(root, poses):
    exp=last_json(root/'native/exploration_memory.jsonl')
    row=last_json(root/'native/center_wall.jsonl')
    if not exp or not poses or len(exp.get('selected',[]))<2:
        return None
    t=exp['elapsed_seconds']
    matching=abs(row.get('elapsed',-100)-t)<.05
    for path in sorted((root/'native/policy_decisions').glob('*.npz'),reverse=True)[:5]:
        try:
            with np.load(path,allow_pickle=False) as d:
                if abs(float(d['elapsed'])-t)>.05:
                    continue
                pose=min(poses,key=lambda r:abs(r[0]-t))
                if abs(pose[0]-t)>.3:
                    return None
                theta=pose[3]-float(d['heading'])
                rot=np.array([[math.cos(theta),-math.sin(theta)],[math.sin(theta),math.cos(theta)]])
                def world(pt):
                    return (pose[1:3]+rot@(np.asarray(pt[:2])-d['robot'])).round(3).tolist()
                return dict(t=t,goal=world(exp['selected']),reason=row.get('reason') if matching else None,
                            surface=world(row['surface']) if matching and row.get('surface') else None)
        except (ValueError,KeyError,OSError,EOFError,zipfile.BadZipFile):
            continue
    return None


suite=Path(sys.argv[1]).expanduser()
live=json.loads((suite/'ops/live.json').read_text())
scores={p.stem:json.loads(p.read_text()) for p in (suite/'scores').glob('*.json')}
tracks={}
for seed in set(scores) | {str(r['seed']) for r in live['active']}:
    root=suite/'runs'/seed
    cache=suite/'ops'/f'track-{seed}.json'
    if seed in scores and cache.is_file():
        tracks[seed]=json.loads(cache.read_text())
        continue
    path=root/'headings.csv'
    if not path.is_file():
        continue
    points=[]
    all_poses=[]
    with path.open() as stream:
        for i,r in enumerate(csv.reader(stream)):
            if not i or len(r)!=4:
                continue
            try:
                point=list(map(float,r))
            except ValueError:
                continue
            all_poses.append(point)
            if not points or point[0]-points[-1][0]>=1:
                points.append(point)
        if points and point[0]>points[-1][0]:
            points.append(point)
    ids=[]
    if (root/'events.jsonl').exists():
        for line in (root/'events.jsonl').read_text().splitlines():
            try:
                event=json.loads(line)
            except ValueError:
                continue
            if 'ids' in event:
                ids=event['ids']
    tracks[seed]=dict(points=[[round(a,3) for a in row] for row in points],ids=ids,decision=decision(root,all_poses))
    if seed in scores:
        tmp=cache.with_suffix('.tmp')
        tmp.write_text(json.dumps(tracks[seed]))
        tmp.replace(cache)
replays={p.stem:json.loads(p.read_text()) for p in (suite/'camera_replays').glob('*.json')}
print(json.dumps(dict(live=live,scores=scores,tracks=tracks,camera_replays=replays),separators=(',',':')))
