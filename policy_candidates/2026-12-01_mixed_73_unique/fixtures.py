"""Materialize reproducible, disjoint Gazebo worlds. Never imported by a policy."""
import argparse
from contextlib import redirect_stdout
import hashlib
import json
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch
import xml.etree.ElementTree as ET

GENERATOR = '27fadcef26cff68369defc46deb559467d945fe02f17bbfcece7b3acca89c11c'
PROFILES = (
    ('standard', dict(demo=True)),
    ('center-start', dict(demo=True, center_start=True)),
    ('chairs-removed', dict(demo=True)),
    ('extra-chairs', dict(demo=True, clutter=True)),
    ('pillars-debris', dict(bumps=True, debris=True)),
    ('more-boxes', dict(demo=True)),
    ('floor-cables', dict(demo=True, cabled=True)),
    ('moving-person', dict(demo=True, follower=True)),
)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def profile(seed):
    return PROFILES[(seed - 730001) % len(PROFILES)]


def materialize(base, dest, seed, generator):
    name, args = profile(seed)
    count = (4, 6) if name == 'more-boxes' else (3, 4)
    args = dict(dict(debris=False, bumps=False, random_start=True), **args)
    if digest(Path(generator.__file__)) != GENERATOR:
        raise ValueError('Fixture generator changed')
    sample = generator.sample_chairs

    def chair_sampler(world, walls, rng):
        params, chairs = sample(world, walls, rng)
        if name == 'chairs-removed':
            world.remove(world.find("model[@name='chair_clusters']"))
            return dict(west={}, east={}, count=0), []
        return params, chairs

    dest.mkdir(parents=True, exist_ok=True)
    out = dest / f'seed-{seed}'
    if not out.is_dir():
        with tempfile.TemporaryDirectory(dir=dest) as staging:
            tmp = Path(staging) / out.name
            with patch.object(generator, 'sample_chairs', chair_sampler), redirect_stdout(sys.stderr):
                generator.build(base, tmp, seed, count, **args)
            tmp.rename(out)
    scene = json.loads((out / 'scene.json').read_text())
    sdf = out / 'world/osp_studio.sdf'
    world = ET.parse(sdf).find('world')
    assert seed == scene['seed'] and len({t['id'] for t in scene['targets']}) == 3
    assert all(world.find(f"model[@name='target_{t['id']}']") is not None for t in scene['targets'])
    assert (world.find("model[@name='follower']") is not None) == (name == 'moving-person')
    assert (scene['chairs']['count'] == 0) == (name == 'chairs-removed')
    assert (world.find("model[@name='chair_clusters']") is None) == (name == 'chairs-removed')
    return dict(seed=seed, profile=name, world_sha256=digest(sdf), start=scene['robot_spawn'],
                chairs=scene['chairs']['count'], boxes=len(scene['obstacles']),
                objects=scene['randomization']['obstacle_count'], generator_sha256=GENERATOR)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('twin', 'base', 'dest'):
        p.add_argument(arg, type=Path)
    p.add_argument('seeds', type=int, nargs='+')
    a = p.parse_args()
    sys.path.insert(0, str(a.twin.resolve()))
    import random_room
    for seed in a.seeds:
        print(json.dumps(materialize(a.base, a.dest, seed, random_room)), flush=True)
