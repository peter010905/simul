"""Inspect the robot's initial SLAM clearance at decisions where no goal survived."""
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt


def rejected_start(root):
    samples = []
    for path in sorted(Path(root).glob('*.npz')):
        with np.load(path,allow_pickle=False) as d:
            elapsed = float(d['elapsed'])
            if elapsed > 5. or int(d['selected_index']) >= 0:
                break
            grid = d['data']
            res = float(d['resolution'])
            x, y = np.floor((d['robot'] - d['origin'][:2]) / res).astype(int)
            if not (0 <= x < grid.shape[1] and 0 <= y < grid.shape[0]):
                continue
            def distance(mask):
                return float(distance_transform_edt(np.pad(mask,1))[y+1,x+1] * res)
            footprint = distance((grid >= 0) & (grid <= 25))
            obstacle = distance(grid <= 25)
            samples.append(dict(decision_s=round(elapsed,3), candidates=len(d['candidates']),
                                known_free_clearance_m=round(footprint,4),
                                distance_to_occupied_or_boundary_m=round(obstacle,4),
                                unknown_inside_departure_clearance=bool(footprint < .23 <= obstacle)))
    return samples
