"""Replay a recorded SLAM decision; the recording has no synchronized Nav2 costmaps."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy import ndimage
from osp_mission._r32_navigation_core import Grid
from osp_mission.adjacent_face import AdjacentFace
from osp_mission.box_orbit import BoxOrbit
from osp_mission.live_obstacles import LiveObjects


def replay(root):
    rows=[json.loads(l) for l in (root/'native/center_wall.jsonl').read_text().splitlines()]
    prev=next(r for r in rows if r['elapsed']==174.744)
    file=next(p for p in sorted((root/'native/policy_decisions').glob('*.npz'))
              if abs(float(np.load(p)['elapsed'])-197.3)<.01)
    with np.load(file) as data:
        grid=Grid(data['data'],float(data['resolution']),(*data['origin'],0.))
        robot=(*data['robot'],float(data['heading']))
    objects=LiveObjects(grid)
    free,dist=grid.reachable(robot[:2],.32)
    clearance=ndimage.distance_transform_edt((grid.cells>=0)&(grid.cells<=25))*grid.resolution
    c=AdjacentFace()
    surface=prev['surface']
    c.arrived(dict(r32_kind='interior_surface',surface_odom=surface),197.)
    goal=c.choose(objects,BoxOrbit(),[],grid,grid,free,dist,clearance,(0.,0.,0.),lambda g:False,robot,197.3)
    component=objects.compact_surface(surface)
    return dict(seed=730002,elapsed=197.3,recorded_surface_map=surface,
                decision_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
                mode='recorded SLAM occupancy used as costmap proxy; fixture truth excluded',
                component_center_map=None if component is None else component[1].tolist(),
                adjacent_goal=None if goal is None else [goal['x'],goal['y'],goal['yaw']],
                adjacent_route_m=None if goal is None else goal['route_m'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    print(json.dumps(replay(p.parse_args().root),indent=2))
