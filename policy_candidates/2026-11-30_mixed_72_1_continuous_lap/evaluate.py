"""Score the wall-lap acceptance criteria using evaluator-only Gazebo records."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import numpy as np


def first_minutes(root):
    headings=np.genfromtxt(root/'headings.csv',delimiter=',',skip_header=1,ndmin=2)
    headings=headings[np.isfinite(headings).all(axis=1)]
    if len(headings)<2 or headings[-1,0]<120.:
        return None
    headings=headings[np.r_[True,np.diff(headings[:,0])>0]]
    if headings[0,0]>.5 or np.diff(headings[headings[:,0]<=121.,0]).max()>1.5:
        raise ValueError('Independent pose record has a gap')
    t=np.arange(0.,120.01,.25)
    xy=np.column_stack([np.interp(t,headings[:,0],headings[:,j]) for j in (1,2)])
    yaw=np.interp(t,headings[:,0],np.unwrap(headings[:,3]))
    travel=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    rotation=(travel/.25<.02) & (abs(np.diff(yaw))/.25>.10)
    sent=[]
    repeat=[]
    for line in (root/'native/center_wall.jsonl').read_text().splitlines():
        r=json.loads(line)
        if r['elapsed']>120.:
            break
        if r['kind']!='wall_lap':
            continue
        pt=r['lap_surface_odom']
        for at,prev in sent:
            if math.dist(pt,prev)<1.:
                repeat.append(dict(at=r['elapsed'],previous=at,distance_m=math.dist(pt,prev)))
                break
        sent.append((r['elapsed'],pt))
    return dict(path_m=float(travel.sum()),stationary_rotation_s=float(rotation.sum()*.25),
                low_translation_s=float((travel/.25<.02).sum()*.25),lap_goals=len(sent),
                repeated_segments=repeat,path_pass=bool(travel.sum()>=28),
                rotation_pass=bool(rotation.sum()*.25<=20))


def evaluate(root):
    result={'first_120s':first_minutes(root)}
    if (root/'metrics.json').exists():
        scorer=Path(__file__).resolve().parents[1]/'2026-11-30_mixed_72_wall_recovery'/'score_episode.py'
        spec=importlib.util.spec_from_file_location('score_episode',scorer)
        module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        result['strict']=module.score(root)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args=parser.parse_args()
    print(json.dumps(evaluate(args.run),indent=2,allow_nan=False))
