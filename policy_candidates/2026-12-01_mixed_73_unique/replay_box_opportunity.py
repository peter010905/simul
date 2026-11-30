"""Evaluator-only upper bound for close, print-facing viewpoints at recorded decisions."""
import argparse
import hashlib
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from osp_mission._r32_navigation_core import Grid, connected_nav_cells
from osp_mission.adaptive_faces import clearance_grid
from osp_mission.box_access import box_routes
from osp_mission.box_orbit import BoxOrbit
from osp_mission.live_obstacles import LiveObjects


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c,-s],[s,c]])


def replay(root, fixture, cost_dir, ident):
    scene = json.loads((fixture/'scene.json').read_text())
    target = next(t for t in scene['targets'] if t['id']==ident)
    box = next(b for b in scene['obstacles'] if b['name']==target['attached_to'])
    target_xy = np.array([target['x'], target['y']])
    center_world = np.array([box['x'], box['y']])
    poses = np.loadtxt(root/'headings.csv', delimiter=',', skiprows=1)
    with (root/'native/center_wall.jsonl').open() as stream:
        decisions = {round(r['elapsed'],3):r['reason'] for r in map(json.loads,stream)}
    counts = Counter()
    possible = []
    for path in sorted((root/'native/policy_decisions').glob('*.npz')):
        if not (cost_dir/path.name).is_file():
            continue
        with np.load(path) as p, np.load(cost_dir/path.name) as c:
            t = round(float(p['elapsed']),3)
            if t not in decisions or 'global' not in c or str(c['global_frame'])!='map':
                continue
            world = poses[np.argmin(abs(poses[:,0]-t))]
            if abs(world[0]-t)>.15 or not 0<=c['observer_start_s']+t-c['global_stamp']<=3.:
                continue
            counts['synchronized_decisions'] += 1
            pose = np.r_[p['robot'],p['heading']]
            rot = rotation(world[3]-pose[2])
            expected = pose[:2]+rot.T@(center_world-world[1:3])
            grid = Grid(p['data'],float(p['resolution']),(*p['origin'][:2],0.))
            objects = LiveObjects(grid)
            centers = list(objects.compact_centers.values())
            if not centers:
                continue
            center = min(centers,key=lambda point:math.dist(expected,point))
            if math.dist(expected,center)>.35:
                continue
            counts['matched_compact_component'] += 1
            def native(name):
                return Grid(c[name],float(c[name+'_resolution']),c[name+'_origin'])
            global_grid = native('global')
            nav = connected_nav_cells(global_grid,pose)
            safe, base_routes = grid.reachable(pose[:2],.32)
            local = None
            transform = (0.,0.,0.)
            if 'local' in c and 0<=c['observer_start_s']+t-c['local_stamp']<=3.:
                frame = str(c['local_frame'])
                if frame=='map' or (frame=='odom' and 'map_to_odom' in c):
                    if frame=='odom':
                        transform=c['map_to_odom']
                    local=(frame,native('local'))
            _, routes=box_routes(grid,global_grid,nav,safe,pose,transform,local,departure=np.isfinite(base_routes))
            # Use a local map frame for the hypothetical orbit, independently of the native odom history.
            orbit=BoxOrbit()
            item=orbit.box(center)
            clearance=clearance_grid(grid)
            options=[]
            for bearing in np.arange(8)*math.pi/4:
                option=orbit.viewpoint(item,bearing,grid,global_grid,nav,routes,clearance,(0.,0.,0.),
                                       lambda goal:objects.chair((goal['x'],goal['y']),.30),pose)
                if option is None:
                    continue
                route,goal=option
                endpoint=world[1:3]+rot@(np.array([goal['x'],goal['y']])-pose[:2])
                ray=target_xy-endpoint
                azimuth=math.atan2(ray[1],ray[0])
                incidence=abs(math.degrees(math.remainder(azimuth+math.pi-target['yaw'],math.tau)))
                optical=abs(math.degrees(math.remainder(azimuth-(goal['yaw']+world[3]-pose[2]),math.tau)))
                distance=float(np.linalg.norm(ray))
                if distance<=1.5 and optical<=30 and incidence<=50:
                    options.append(dict(route_m=round(route,3),goal_to_print_m=round(distance,3),
                        body_bearing_deg=round(optical,1),face_angle_deg=round(incidence,1)))
            if options:
                possible.append(dict(elapsed_s=t,native_decision=decisions[t],local_grid_used=local is not None,
                                     decision_file=path.name, decision_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                                     costmaps_sha256=hashlib.sha256((cost_dir/path.name).read_bytes()).hexdigest(),
                                     **min(options,key=lambda v:v['route_m'])))
    return dict(seed=scene['seed'],missing_id=ident,counts=dict(counts),decisions_with_close_view=len(possible),
                opportunities=possible,scope='Post-run target-directed upper bound on recorded SLAM and global Nav2 grids. Rolling local grid used only with a recorded transform or map frame. Previous exclusions, controller execution and optical occlusion by objects above the scan plane are unverified.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('root','fixture','cost_dir'):
        p.add_argument(name,type=Path)
    p.add_argument('ident',type=int)
    a=p.parse_args()
    print(json.dumps(replay(a.root,a.fixture,a.cost_dir,a.ident),indent=2))
