"""Replay the conditional first departure on synchronized SLAM, costmaps, scan and TF."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from osp_mission._r32_navigation_core import Grid
from osp_mission.escape_route import EscapeRoutes
from osp_mission.mission import Mission


def replay(root,captured,require_observed=False):
    decisions=sorted((root/'native/policy_decisions').glob('*.npz'))
    state=EscapeRoutes(require_observed_space=True) if require_observed else EscapeRoutes()
    for misses,path in enumerate(decisions,1):
        with np.load(path) as d:
            elapsed=float(d['elapsed'])
            if elapsed>4. or int(d['selected_index'])>=0:
                break
            grid=Grid(d['data'],float(d['resolution']),(*d['origin'][:2],0.))
            _,routes=grid.reachable(d['robot'],.32)
            count=len(d['candidates'])
        other=captured/path.name
        if misses<2 or not other.is_file():
            continue
        with np.load(other) as z:
            required=('scan_ranges','map_pose','odom_pose','laser_pose','global','local')
            if not all(k in z for k in required):
                continue
            def cost(name):
                return Grid(z[name],float(z[name+'_resolution']),z[name+'_origin'])
            clock=float(z['observer_start_s'])+elapsed
            ages=[clock-float(z[k+'_stamp']) for k in ('global','local','scan')]
            if any(not -.1<=a<=b for a,b in zip(ages,(3.,3.,1.))):
                continue
            frame=str(z['local_frame'])
            if frame not in ('odom','map') or str(z['global_frame'])!='map':
                continue
            scan=SimpleNamespace(ranges=z['scan_ranges'],angle_min=float(z['scan_angle_min']),
                                 angle_increment=float(z['scan_angle_increment']),
                                 range_min=float(z['scan_range_min']),range_max=float(z['scan_range_max']))
            sample=[]
            def checked():
                proposal=state.select(cost('global'),cost('local'),z['map_pose'],z[frame+'_pose'],
                                      z['odom_pose'],scan,z['laser_pose'],.6,.9,math.radians(15),
                                      **({'slam_grid':grid} if require_observed else {}))
                if proposal is None:
                    return False
                point,yaw,_,mean_cost=proposal
                sample.append(dict(goal=point.tolist(),distance_m=round(float(np.linalg.norm(point-z['map_pose'][:2])),3),
                                   heading=yaw,mean_route_cost=mean_cost))
                return True
            # Rear clearance was not recorded by the observer. Only assert the
            # positive forward option, which has priority over any rear behavior.
            owner=SimpleNamespace(now=lambda:elapsed,started=0.,targets={},first_departure_pending=True,
                                  p=lambda k:True,open_escape=checked,navigation_flow=None,rear_clear=False,
                                  get_logger=lambda:SimpleNamespace(info=lambda *args:None))
            active=Mission.start_departure(owner,SimpleNamespace(phase='perimeter',misses=misses),routes)
            return dict(seed=int(root.name),decision=path.name,elapsed_s=round(elapsed,3),candidates=count,
                        slam_connected_cells=int(np.isfinite(routes).sum()),capture_sha256=hashlib.sha256(other.read_bytes()).hexdigest(),
                        age_s=dict(zip(('global','local','laser'),np.round(ages,3))),checked_goal=sample[0] if active else None)
    raise ValueError('No matched scan, costmaps and transforms for a rejected start')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('captured',type=Path)
    p.add_argument('--observed', action='store_true', help='Use the SLAM-checked departure from .73.15')
    a=p.parse_args();print(json.dumps(replay(a.root,a.captured,a.observed),indent=2))
