"""Exercise a lateral retry on a recorded strong miss. Historical exposure uses a SLAM cost proxy."""
import argparse
import json
from pathlib import Path
import numpy as np
from osp_mission._r32_navigation_core import Grid
from osp_mission.bearing_advance import BearingAdvance


def replay(root):
    select=list(map(json.loads,(root/'native/center_wall.jsonl').read_text().splitlines()))
    first=next(r for r in select if r.get('bearing_tier')=='strong' and r.get('bearing_advance_id')==203)
    following=next(r for r in select if r['elapsed']>first['elapsed'])
    elapsed=following['elapsed']
    memory=list(map(json.loads,(root/'native/exploration_memory.jsonl').read_text().splitlines()))
    xyz=next(r['selected'] for r in memory if abs(r['elapsed_seconds']-first['elapsed'])<.05)
    for p in sorted((root/'native/policy_decisions').glob('*.npz')):
        with np.load(p,allow_pickle=False) as d:
            if abs(float(d['elapsed'])-elapsed)>.05:
                continue
            grid=Grid(d['data'],float(d['resolution']),(*d['origin'],0.))
            pose=(*d['robot'],float(d['heading']))
            safe,dist=grid.reachable(pose[:2],.32)
            a=BearingAdvance()
            goal=dict(x=xyz[0],y=xyz[1],yaw=xyz[2],bearing_tier='strong',bearing_advance_id=203,
                      bearing_origin=tuple(xyz[:2]),bearing_view_odom=tuple(xyz[:2]),bearing_yaw=xyz[2],
                      bearing_pixels=first['bearing_pixels'],bearing_stamp=first['elapsed'],face_inspection=True)
            a.dispatched(goal)
            a.missed(goal,elapsed)
            side=a.choose(grid,grid,safe,safe,dist,pose,(0.,0.,0.),set(),elapsed,600-elapsed,lambda _:False)
            return dict(seed=730105,elapsed=elapsed,recorded_next=following['reason'],strong_goal_map=xyz,
                        validation='SLAM occupancy as costmap proxy; history at arrival reconstructed; no fixture truth',
                        side=None if side is None else {k:side[k] for k in ('x','y','yaw','bearing_side_m','distance')})
    raise ValueError('Recorded next decision missing')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    print(json.dumps(replay(p.parse_args().root),indent=2))
