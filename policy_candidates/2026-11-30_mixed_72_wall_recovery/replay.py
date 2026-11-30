"""Replay RGB proposals and compare strict recognition inputs against the frozen parent."""
import argparse
import bisect
import csv
import importlib.util
import json
import math
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np
from osp_mission.marker_pair import decode
from osp_mission.bearing_advance import BearingAdvance
from osp_mission.relook_timing import ExposureRate


def replay(args):
    run, parent_file, first, last = args
    spec = importlib.util.spec_from_file_location('parent_decode', parent_file)
    parent = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(parent)
    metrics = json.loads((run/'metrics.json').read_text())
    ids = set(map(int, metrics['registered_s']))
    expected = {t['id'] for t in json.loads((run/'scene.json').resolve().read_text())['targets']}
    headings = list(csv.DictReader((run/'headings.csv').open()))
    times = [float(row['elapsed_sim_s']) for row in headings]
    fx, _, cx = metrics['camera']['camera_info']['k'][:3]
    cv2.setNumThreads(1)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    state, clock = BearingAdvance(), ExposureRate()
    events, supported = [], set()
    frames = different = 0
    for entry in csv.DictReader((run/'frames.csv').open()):
        t = float(entry['elapsed_sim_s'])
        if not first <= t <= last:
            continue
        image = cv2.imread(str(run/'camera'/f"{int(entry['frame']):05d}.jpg"), 0)
        if image is None:
            raise RuntimeError(f'Missing JPEG {entry} in {run}')
        fps = clock.observe(t)
        cues = []
        corners, found = decode(image, dictionary, cue_rows=cues)
        before, prior = parent.decode(image, dictionary)
        different += int(not np.array_equal(found, prior) or len(before) != len(corners)
                         or any(not np.array_equal(a,b) for a,b in zip(corners,before)))
        frames += 1
        for ident, uv, pixels, verified in cues:
            pose = headings[min(bisect.bisect_left(times, t), len(times)-1)]
            yaw = float(pose['yaw_rad']) - math.atan2(float(uv[0])-cx, fx)
            tier = state.observe(dict(id=ident, stamp=t, origin_odom=(float(pose['x']),float(pose['y'])),
                                      yaw_odom=yaw, pixels=pixels, verified=bool(verified),fps=fps), t)
            if tier:
                supported.add((ident,tier))
            if last-first < 30:
                events.append(dict(id=ident,t=t,verified=bool(verified),tier=tier,normalized_px=pixels))
    return dict(run=run.name,frames=frames,strict_quad_or_id_differences=different,
                supported=sorted(supported),off_scene_supported=sorted({i for i,_ in supported}-expected),
                original_off_scene_registrations=sorted(ids-expected),events=events)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('parent_marker_pair',type=Path)
    p.add_argument('runs',type=Path,nargs='+')
    p.add_argument('--first',type=float,default=0.)
    p.add_argument('--last',type=float,default=1000.)
    p.add_argument('--workers',type=int,default=2)
    a=p.parse_args()
    with ProcessPoolExecutor(a.workers) as pool:
        rows=list(pool.map(replay, [(r,a.parent_marker_pair,a.first,a.last) for r in a.runs]))
    print(json.dumps(dict(rows=rows,frames=sum(r['frames'] for r in rows),
                          strict_quad_or_id_differences=sum(r['strict_quad_or_id_differences'] for r in rows)),indent=2))
