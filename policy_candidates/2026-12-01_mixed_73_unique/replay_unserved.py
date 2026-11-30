"""Replay the shipped first-look selector on recorded policy and Nav2 inputs."""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np

from osp_mission._r32_navigation_core import Grid, connected_nav_cells
from osp_mission.adaptive_faces import clearance_grid
from osp_mission.adjacent_face import AdjacentFace
from osp_mission.box_access import box_routes
from osp_mission.box_orbit import BoxOrbit
from osp_mission.box_views import local_boxes
from osp_mission.live_obstacles import LiveObjects
from osp_mission.unserved_boxes import UnservedBoxes
from diagnose import rows, transformed


def endpoint(decision, observed, goal, target):
    world = transformed(decision, [goal['x'], goal['y']], observed)
    data = dict(route_m=round(goal['route_m'], 3), world=world.round(3).tolist())
    if target is not None:
        delta = world - [target['x'], target['y']]
        axis = math.atan2(delta[1], delta[0])
        data.update(distance_m=round(float(np.linalg.norm(delta)), 3),
            incidence_deg=round(abs(math.degrees(math.remainder(axis-target['yaw'], math.tau))), 1),
            bearing_deg=round(abs(math.degrees(math.remainder(axis+math.pi-goal['yaw']-observed[3]+decision['heading'], math.tau))), 1))
    return data


def replay(suite, seed):
    root = suite/'runs'/str(seed)
    score = json.loads((suite/'scores'/f'{seed}.json').read_text())
    scene = json.loads((suite/'fixtures'/f'seed-{seed}'/'scene.json').read_text())
    poses = np.loadtxt(root/'headings.csv', delimiter=',', skiprows=1)
    poses = poses[np.isfinite(poses).all(axis=1)]
    registration = {int(i): t for i, t in score['registered_s'].items()}
    with next((root/'native').glob('*/markers.csv')).open() as stream:
        locations = {int(r['id']): (float(r['x']), float(r['y'])) for r in csv.DictReader(stream)}
    choices = {round(r['elapsed'], 3): r for r in rows(root/'native/center_wall.jsonl')}
    state = UnservedBoxes()
    findings = []
    identity = (0., 0., 0.)
    for path in sorted((root/'native/policy_decisions').glob('*.npz')):
        with np.load(path) as data:
            t = round(float(data['elapsed']), 3)
            original = choices.get(t)
            if original is None:
                continue
            pose = (*data['robot'], float(data['heading']))
            raw = Grid(data['data'], float(data['resolution']), (*data['origin'][:2], 0.))
            objects = LiveObjects(raw)
            grid = Grid(np.where(objects.virtual, 100, raw.cells), raw.resolution, raw.origin)
            known = {i: locations[i] for i, stamp in registration.items() if stamp <= t and i in locations}
            state.observe(local_boxes(grid, pose), pose, identity, t, known)
            prior_goal = dict(r32_kind=original['kind'], surface_odom=original.get('surface'))
            cp = suite/'costmap_evidence'/str(seed)/path.name
            allowed = original['reason'] in ('wall_box_gain_per_second','interior_first_exploration',
                                             'region_escape','regional_camera_gain_per_route')
            if (not allowed or len(known) >= 3 or not cp.is_file() or t < 180. or t > 570.
                    or original.get('wall_lap', {}).get('phase') == 'perimeter'):
                state.dispatched(prior_goal, t)
                continue
            with np.load(cp) as costs:
                now = float(costs['observer_start_s']) + t
                def fresh(name):
                    return name in costs and 0 <= now - costs[name+'_stamp'] <= 3.
                def native(name):
                    return Grid(costs[name], float(costs[name+'_resolution']), costs[name+'_origin'])
                if not fresh('global') or str(costs['global_frame']) != 'map':
                    state.dispatched(prior_goal, t)
                    continue
                global_grid = native('global')
                local = None
                tf = identity
                if fresh('local'):
                    frame = str(costs['local_frame'])
                    if frame == 'map' or (frame == 'odom' and 'map_to_odom' in costs):
                        local = (frame, native('local'))
                        if frame == 'odom':
                            tf = costs['map_to_odom']
                def navigation(start):
                    nav = connected_nav_cells(global_grid, start)
                    reachable, dist = grid.reachable(start[:2], .32)
                    _, routes = box_routes(grid, global_grid, nav, reachable, start, tf, local, departure=np.isfinite(dist))
                    return nav, routes
                def veto(goal):
                    return objects.chair((goal['x'], goal['y']), .30)
                nav, routes = navigation(pose)
                clearance = clearance_grid(grid)
                goal = state.choose(objects, grid, global_grid, nav, routes, clearance, data['viewed'], pose,
                                    identity, known.values(), t, 600.-t, veto)
                state.dispatched(goal if goal is not None else prior_goal, t)
                if goal is None:
                    continue
                observed = poses[np.argmin(abs(poses[:, 0]-t))]
                if abs(observed[0]-t) > .30:
                    continue
                decision = dict(robot=data['robot'], heading=pose[2])
                world = transformed(decision, goal['unserved_box_odom'], observed)
                boxes = [b for b in scene['obstacles'] if math.dist(world,(b['x'],b['y'])) <= .30]
                name = boxes[0]['name'] if len(boxes) == 1 else None
                target = next((m for m in scene['targets'] if m['attached_to'] == name), None)
                row = dict(elapsed=t, original_reason=original['reason'], match=name,
                           id=None if target is None else target['id'], local_used=local is not None,
                           first=endpoint(decision,observed,goal,target))
                arrived = (goal['x'], goal['y'], goal['yaw'])
                follow = AdjacentFace()
                follow.arrived(goal, t)
                new_nav, new_routes = navigation(arrived)
                peek = follow.choose(objects, BoxOrbit(), list(known.values()), grid, global_grid,
                                     new_nav, new_routes, clearance, identity, veto, arrived, t+.7)
                if peek is not None:
                    row['second_if_arrived'] = endpoint(decision,observed,peek,target)
                findings.append(row)
    return dict(seed=seed, version=score['version'], strict=score['strict_pass'] and score['raw_strict_pass'],
                world_sha256=score['world_sha256'], proposals=findings)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite',type=Path)
    parser.add_argument('seeds',type=int,nargs='+')
    args=parser.parse_args()
    for seed in args.seeds:
        print(json.dumps(replay(args.suite,seed)),flush=True)
