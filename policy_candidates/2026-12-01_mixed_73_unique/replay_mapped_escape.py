"""Check candidate recovery routes against SLAM at the glass contact and at two recorded departures."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from osp_mission._r32_navigation_core import Grid
from osp_mission.adaptive_faces import indices, clearance_grid
from osp_mission.escape_route import EscapeRoutes, returns_to_observed_space, route_cost


def replay(decision_path, cost_path, contact=False):
    with np.load(decision_path) as p, np.load(cost_path) as c:
        slam = Grid(p['data'], float(p['resolution']), (*p['origin'][:2], 0.))
        grids = {k: Grid(c[k], float(c[k+'_resolution']), c[k+'_origin']) for k in ('global','local')}
        out = dict(elapsed_s=round(float(p['elapsed']), 3),
                   decision_sha256=hashlib.sha256(decision_path.read_bytes()).hexdigest(),
                   costmaps_sha256=hashlib.sha256(cost_path.read_bytes()).hexdigest())
        if contact:
            # No scan was retained after 10 seconds in this episode. Only test mapped geometry here.
            pose = np.r_[p['robot'], p['heading']]
            distances = np.linspace(0., .6, 25)
            points = pose[:2] + distances[:, None] * np.array([math.cos(pose[2]), math.sin(pose[2])])
            rr, cc = indices(slam, points)
            local_pose = np.r_[pose[:2]+c['map_to_odom'][:2], pose[2]]
            assert abs(c['map_to_odom'][2]) < 1e-8
            clearance = clearance_grid(slam)
            angles = [deg for deg in range(-180,180,10) if
                      returns_to_observed_space(slam, clearance, pose, math.radians(deg), distances)
                      and route_cost(grids['global'],pose,math.radians(deg),distances) is not None
                      and route_cost(grids['local'],local_pose,math.radians(deg),distances) is not None]
            out.update(measured_robot=pose.tolist(),old_goal=points[-1].tolist(),
                       samples=len(rr),unknown_samples=int((slam.cells[rr,cc] < 0).sum()),
                       global_cost=route_cost(grids['global'],pose,0.,distances),
                       local_cost=route_cost(grids['local'],local_pose,0.,distances),
                       original_heading_accepted=0 in angles, slam_costmap_headings_deg=angles,
                       scan_available='scan_ranges' in c)
        else:
            scan = SimpleNamespace(ranges=c['scan_ranges'],angle_min=float(c['scan_angle_min']),
                                   angle_increment=float(c['scan_angle_increment']),
                                   range_min=float(c['scan_range_min']),range_max=float(c['scan_range_max']))
            args = (grids['global'], grids['local'], c['map_pose'], c[str(c['local_frame'])+'_pose'],
                    c['odom_pose'],scan,c['laser_pose'],.6,.9,math.radians(15))
            for label, required in [('previous',False),('revised',True)]:
                goal = EscapeRoutes(require_observed_space=required).select(*args, slam_grid=slam if required else None)
                out[label] = None if goal is None else dict(goal=goal[0].tolist(),yaw=goal[1],cost=goal[3])
        return out


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('decision',type=Path)
    parser.add_argument('costmap',type=Path)
    parser.add_argument('--contact',action='store_true')
    args=parser.parse_args()
    print(json.dumps(replay(args.decision, args.costmap, args.contact),indent=2))
