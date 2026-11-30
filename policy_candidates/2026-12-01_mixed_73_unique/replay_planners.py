"""Run the installed NavFn and Smac2D on a captured raw grid and actual stalled navigation goals."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile

import numpy as np


def replay(root,raw,binary):
    pattern=re.compile(r'GridBased plugin failed to plan from \(([-\d.]+), ([-\d.]+)\) to \(([-\d.]+), ([-\d.]+)\)')
    failures=[tuple(map(float,m.groups())) for m in pattern.finditer((root/'launch.log').read_text(errors='replace'))]
    if not failures:
        raise ValueError('No failed NavFn start and goal in the mission log')
    start=np.array(failures[-1][:2])
    stable=[r[2:] for r in failures if np.linalg.norm(np.asarray(r[:2])-start)<=.04]
    goals=list(dict.fromkeys(stable))[-12:]
    with np.load(raw) as z:
        stamp=float(z['stamp'])
        cost=z['cost']
        h,w=cost.shape
        header=(w,h,float(z['resolution']),*z['origin'],*start)
        ij=np.floor((start-z['origin'])/z['resolution']).astype(int)
        start_cost=int(cost[ij[1],ij[0]])
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'cost.bin'
            cost.tofile(p)
            payload='\n'.join(' '.join(map(str,v)) for v in [header,*goals])+'\n'
            cp=subprocess.run([str(binary.resolve()),str(p)],capture_output=True,input=payload,text=True,timeout=60,check=True)
    results=[]
    for line in cp.stdout.splitlines():
        if line.startswith('GOAL '):
            _,x,y,nav,smac=line.split()
            results.append(dict(goal_map=[float(x),float(y)],NavFn=int(nav),Smac2D=int(smac)))
    if len(results)!=len(goals):
        raise ValueError('Missing native plugin response')
    return dict(seed=int(root.name),raw_grid_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(),
                raw_grid_stamp_s=stamp,start_map=start.tolist(),raw_start_cost=start_cost,
                logged_failures_near_start=len(stable),different_goals_near_start=len(set(stable)),
                note='Both installed planners use the same recorded raw grid and the coordinates rounded in the Nav2 log.',
                goals=results)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for arg in ('root','raw','binary'):
        p.add_argument(arg,type=Path)
    a=p.parse_args()
    print(json.dumps(replay(a.root,a.raw,a.binary),indent=2))
