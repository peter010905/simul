"""Compare both strict decoding pipelines on original JPEGs and replay odom-relative cues."""
import argparse
import bisect
import collections
import csv
import importlib.util
import json
import math
from pathlib import Path

import cv2
import numpy as np
from osp_mission.bearing_advance import BearingAdvance
from osp_mission.marker_pair import decode
from osp_mission.relook_timing import ExposureRate


def replay(root, parent, first, last):
    heading = list(csv.DictReader((root / 'headings.csv').open()))
    times = [float(row['elapsed_sim_s']) for row in heading]
    metrics = json.loads((root / 'metrics.json').read_text())
    fx, _, cx = metrics['camera']['camera_info']['k'][:3]
    state, clock = BearingAdvance(), ExposureRate()
    old, new, tiers = (collections.Counter() for _ in range(3))
    changes = count = 0
    events = []
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    for row in csv.DictReader((root/'frames.csv').open()):
        stamp = float(row['elapsed_sim_s'])
        if not first <= stamp <= last:
            continue
        image = cv2.imread(str(root / 'camera' / f"{int(row['frame']):05d}.jpg"), 0)
        if image is None:
            raise ValueError(f"Missing frame {row['frame']}")
        cues, prior = [], []
        corners, ids = decode(image, dictionary, cue_rows=cues)
        previous, before = parent.decode(image, dictionary, cue_rows=prior)
        changes += int(not np.array_equal(ids, before) or len(corners) != len(previous)
                       or any(not np.array_equal(a, b) for a, b in zip(corners, previous)))
        count += 1
        old.update(i for i, *_ in prior)
        new.update(i for i, *_ in cues)
        fps = clock.observe(stamp)
        for ident, uv, pixels, verified in cues:
            i = min(bisect.bisect_left(times, stamp), len(times)-1)
            if i and abs(times[i-1]-stamp) < abs(times[i]-stamp):
                i -= 1
            pose = heading[i]
            yaw = float(pose['yaw_rad']) - math.atan2(float(uv[0])-cx, fx)
            tier = state.observe(dict(id=ident, stamp=stamp, pixels=pixels, fps=fps,
                                 origin_odom=(float(pose['x']), float(pose['y'])),
                                 yaw_odom=yaw, verified=bool(verified), weak_quality=True), stamp)
            if tier:
                tiers[(ident, tier)] += 1
            if last-first <= 10:
                events.append(dict(frame=int(row['frame']), t=stamp, id=ident, strict=bool(verified), tier=tier))
    return dict(source=root.name, frames=count, strict_quad_or_id_differences=changes, old_native=dict(old),
                new_native=dict(new), supported=[[*k, n] for k,n in sorted(tiers.items())],
                archived_ids=sorted({key[0] for key in state.archive}), events=events)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('parent_marker_pair', type=Path)
    parser.add_argument('--first', type=float, default=0.)
    parser.add_argument('--last', type=float, default=610.)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    spec = importlib.util.spec_from_file_location('parent_marker_pair', args.parent_marker_pair)
    parent = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(parent)
    print(json.dumps(replay(args.run, parent, args.first, args.last), indent=2))
