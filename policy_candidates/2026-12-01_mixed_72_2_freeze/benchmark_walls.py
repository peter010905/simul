"""Time wall-only work using recorded SLAM maps and connected distances. Times in milliseconds."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy import ndimage
from osp_mission._r32_navigation_core import Grid
from osp_mission.live_obstacles import LiveObjects
from osp_mission.wall_coverage_map import WallCoverageMap


def evaluate(root):
    samples = []
    for path in sorted(root.glob('*.npz')):
        with np.load(path) as row:
            grid = Grid(row['data'], float(row['resolution']), (*row['origin'], 0.))
            robot = (*row['robot'], float(row['heading']))
        objects = LiveObjects(grid)
        floor = (grid.cells >= 0) & (grid.cells <= 25)
        clearance = ndimage.distance_transform_edt(np.pad(floor, 1))[1:-1,1:-1]
        _, distances = grid.reachable(robot[:2], .32, distance_cells=clearance)
        walls = WallCoverageMap()
        t0 = perf_counter()
        walls.update(grid, objects, 0.)
        t1 = perf_counter()
        walls.update(grid, objects, .1)
        t2 = perf_counter()
        walls.choose(grid, grid, distances, clearance * grid.resolution, robot, 200., lambda goal: False, objects)
        t3 = perf_counter()
        samples.append([1000*(t1-t0), 1000*(t2-t1), 1000*(t3-t2)])
    if not samples:
        raise ValueError(f'No maps in {root}')
    a = np.asarray(samples)
    groups = dict(cold_map_fit=a[:,0], cached_map=a[:,1], wall_selection=a[:,2], cold_fit_plus_selection=a[:,0]+a[:,2])
    return dict(maps=len(a), note='SLAM as costmap proxy. Includes all unseen cells. Excludes separate LiveObjects and route preparation.',
                milliseconds={k:dict(median=float(np.median(v)), p95=float(np.quantile(v,.95)), maximum=float(max(v)),
                                       over_100_ms=int((v>=100.).sum())) for k,v in groups.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshots',type=Path)
    print(json.dumps(evaluate(parser.parse_args().snapshots), indent=2))
