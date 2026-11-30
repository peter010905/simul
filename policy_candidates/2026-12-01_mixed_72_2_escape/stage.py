"""Build the Gazebo recovery candidate from .72.2 or the exact failed backup0 variant."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
BASE_MANIFEST = '02fd4a03038442adcc8259573d7e55ca5ffd80b410d933031d30685bfe8738a1'
BACKUP0_MISSION = '19d7ca43b59eb9c51e0e1b480abf231d5647df861d644a3437fde7f897f7b34b'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stage(parent, output):
    parent, output = parent.resolve(), output.resolve()
    if output.exists() or output.is_relative_to(parent):
        raise ValueError('Expected a new sibling workspace')
    manifest = parent/'mixed_72_2_manifest.json'
    if digest(manifest) != BASE_MANIFEST:
        raise ValueError('Expected frozen .72.2')
    sources = json.loads(manifest.read_text())['sources']
    if (parent/'rotation_variant.json').exists():
        variant = json.loads((parent/'rotation_variant.json').read_text())
        if (variant['successful_backup_settle_s'] != 0 or variant['gazebo_lap_yaw_toward_wall_deg'] != 0
                or variant.get('complete_registered_box', False)):
            raise ValueError('Expected the isolated backup0 comparison parent')
        sources['osp_mission/mission.py'] = BACKUP0_MISSION
    sources['launch/robot.launch.py'] = '5e0dd600c21560dfc899408562fd9092227783f3ec92e86cf0e008a238334de2'
    for name, sha in sources.items():
        if digest(parent/'src/osp_mission'/name) != sha:
            raise ValueError(f'Parent mismatch in {name}')
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        ws = Path(temp)/'stage'
        for name in ('src', 'frozen-config'):
            shutil.copytree(parent/name, ws/name, ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
        for f in (*parent.glob('*.json'), *parent.glob('*.yaml')):
            shutil.copy2(f, ws/f.name)
        pkg = ws/'src/osp_mission'
        for name, location in [('escape_route.py','osp_mission'), ('recovery.xml','config')]:
            shutil.copy2(HERE/name, pkg/location/name)
        subprocess.run(['patch','--batch','--fuzz=0','-p1','-i',str(HERE/'mission.patch')], cwd=pkg, check=True)
        files = ('osp_mission/mission.py','osp_mission/escape_route.py','launch/robot.launch.py',
                 'config/recovery.xml','config/slam.yaml')
        (ws/'mixed_escape_manifest.json').write_text(json.dumps(dict(
            parent_manifest=BASE_MANIFEST, parent_mission=sources['osp_mission/mission.py'],
            sources={name:digest(pkg/name) for name in files}), indent=2)+'\n')
        ws.rename(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('parent',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    stage(args.parent,args.output)
