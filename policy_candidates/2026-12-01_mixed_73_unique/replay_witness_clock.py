"""Replay a frozen observer's proximity callback on the delivered pose/ID stream."""
import argparse
import ast
import csv
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

SOURCE = '2c2c30ce9709c8bce29d9ef30eefa139a9ddbaa8aee0bc63408a7aa4e450be50'


def callbacks(source, *, stamp_to_seconds=float):
    original = Path(source).read_bytes()
    if hashlib.sha256(original).hexdigest() != SOURCE:
        raise ValueError('Observer source differs from the one used in this panel')
    before = original.decode()
    check = 'if i in self.current:\n                        self.witness.setdefault(i,dt)'
    if before.count(check) != 1:
        raise ValueError('Missing proximity latch')
    after = before.replace(check, check.replace('i in self.current:', 'i in self.current and dt >= self.registered.get(i,math.inf):'))
    functions = []
    for text in (before, after):
        cls = next(node for node in ast.parse(text).body if isinstance(node, ast.ClassDef) and node.name == 'Trial')
        method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == 'truth')
        # The recorded times are already elapsed simulation seconds.
        scope = dict(math=math, seconds=stamp_to_seconds)
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), scope)
        functions.append(scope['truth'])
    return functions


def replay(episode, scene, score, functions):
    targets = {t['id']:(t['x'],t['y']) for t in scene['targets']}
    registration = {int(k):round(t,4) for k,t in score['registered_s'].items()}
    states = [SimpleNamespace(targets=targets, current=set(), registered=registration, start_sim=0.,
                poses=0, csv=SimpleNamespace(writerow=lambda row:None), bump=False, nearest={},
                crossed={}, witness={}, pair_at=None) for fn in functions]
    point = SimpleNamespace(x=0., y=0.)
    header = SimpleNamespace(stamp=0.)
    transform = SimpleNamespace(child_frame_id='turtlebot4', header=header,
                                transform=SimpleNamespace(translation=point))
    message = SimpleNamespace(transforms=[transform])
    with (episode/'trajectory.csv').open() as stream:
        for row in csv.DictReader(stream):
            header.stamp = float(row['elapsed_sim_s'])
            point.x = float(row['world_x'])
            point.y = float(row['world_y'])
            ids = set(map(int, row['registered_ids'].split()))
            for state, fn in zip(states, functions):
                state.current = ids
                fn(state,message)
    logged = {int(k):round(t,4) for k,t in score['near_after_registration_s'].items()}
    if states[0].witness != logged:
        raise ValueError(f'Original callback disagrees with native receipt {score["seed"]}')
    if any(t < registration[i] for i,t in states[1].witness.items()):
        raise ValueError('Post-registration replay accepted an earlier pose')
    changes = {i:dict(registered_s=registration[i],original_near_s=t,
                      first_valid_near_s=states[1].witness.get(i),rgb_s=score['onboard_proof_s'].get(str(i)))
               for i,t in logged.items() if t != states[1].witness.get(i)}
    return dict(seed=score['seed'], logged_ids=sorted(logged), corrected_ids=sorted(states[1].witness), changes=changes)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite',type=Path)
    parser.add_argument('observer',type=Path)
    args=parser.parse_args()
    functions=callbacks(args.observer)
    for path in sorted((args.suite/'scores').glob('*.json')):
        score=json.loads(path.read_text())
        if 'strict_pass' in score:
            episode=args.suite/'runs'/path.stem
            scene=json.loads((args.suite/'fixtures'/f'seed-{path.stem}'/'scene.json').read_text())
            print(json.dumps(replay(episode,scene,score,functions)),flush=True)
