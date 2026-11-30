"""Run both installed Jazzy planner plugins with the recorded 3802 scan and costmaps."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace

import numpy as np

from osp_mission._r32_navigation_core import Grid
from osp_mission.escape_route import EscapeRoutes


def legacy_goal(scan, map_pose, laser):
    angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment + laser[2]
    ranges = np.where(np.isposinf(scan.ranges), scan.range_max, scan.ranges)
    ranges = np.where(np.isfinite(ranges) & (ranges >= scan.range_min), ranges, np.nan)
    best = None
    for center in np.linspace(-math.pi, math.pi, 36, endpoint=False):
        diff = angles - center
        sector = np.abs(np.arctan2(np.sin(diff), np.cos(diff))) < math.radians(15)
        values = ranges[sector]
        if len(values) and not np.isnan(values).all():
            distance = float(np.nanmin(values))
            if best is None or distance > best[0]:
                best = (distance, center)
    heading = map_pose[2] + best[1]
    return map_pose[:2] + .6 * np.array([math.cos(heading), math.sin(heading)])


def replay(snapshot, raw, binary):
    with np.load(snapshot) as z, np.load(raw) as nav:
        def grid(key):
            return Grid(z[key],float(z[key+'_res']),z[key+'_origin'])
        scan = SimpleNamespace(ranges=z['ranges'], angle_min=z['spec'][0], angle_increment=z['spec'][1],
                               range_min=z['spec'][2], range_max=z['spec'][3])
        global_grid, local_grid = grid('global'), grid('local')
        assert nav['cost'].shape == global_grid.cells.shape
        assert np.allclose(nav['origin'], global_grid.origin[:2]) and np.isclose(nav['resolution'],global_grid.resolution)
        history = EscapeRoutes()
        goals = [legacy_goal(scan,z['pose'],z['laser'])]
        while result := history.select(global_grid,local_grid,z['pose'],z['odom_pose'],z['odom_pose'],
                                       scan,z['laser'],.6,.9,math.radians(15)):
            point, _, endpoint, cost = result
            goals.append(point)
            history.attempts.append((endpoint,cost))
        h, w = nav['cost'].shape
        header = [w, h, float(nav['resolution']), *nav['origin'], *z['pose'][:2]]
        payload = '\n'.join(' '.join(map(str, row)) for row in [header,*goals])+'\n'
        with tempfile.TemporaryDirectory() as temp:
            buf = Path(temp)/'costmap.bin'
            nav['cost'].tofile(buf)
            output = subprocess.run([str(binary.resolve()),str(buf)],input=payload,text=True,
                                    capture_output=True,check=True).stdout
    rows = []
    for line in output.splitlines():
        if line.startswith('GOAL '):
            _, x, y, default, recovery = line.split()
            rows.append(dict(map_xy=[float(x),float(y)], NavFn_path_poses=int(default),Smac2D_path_poses=int(recovery)))
    if len(rows) != len(goals) or len(rows)<2:
        raise RuntimeError('Missing native planner results')
    return dict(input_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (snapshot,raw)},
                original_goal=rows[0], recovery_goals=rows[1:])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('snapshot','raw','binary'):
        parser.add_argument(key,type=Path)
    a=parser.parse_args()
    print(json.dumps(replay(a.snapshot,a.raw,a.binary),indent=2))
