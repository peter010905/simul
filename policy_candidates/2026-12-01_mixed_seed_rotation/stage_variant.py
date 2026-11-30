"""Build a Gazebo-only candidate from the frozen .72.2 source. Ground truth never enters this stage."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


PARENT_MANIFEST = '02fd4a03038442adcc8259573d7e55ca5ffd80b410d933031d30685bfe8738a1'
BASE = (1., 0)
OPTIONS = ((0., 0), (1., 0, True), (0., 0, True), (.25, 0), (1., 15), (0., 15), (.25, 15),
           (1., 30), (0., 30), (.25, 30), BASE)


def label(parameters):
    pause, yaw = parameters[:2]
    suffix = '-boxdone' if len(parameters) == 3 else ''
    return f'backup{round(pause*1000)}-yaw{yaw}{suffix}'


def replace_once(path, old, new):
    text=path.read_text()
    if text.count(old)!=1:
        raise ValueError(f'Unexpected source in {path}')
    path.write_text(text.replace(old,new))


def stage(parent, output, parameters):
    parent, output=parent.resolve(), output.resolve()
    if parameters not in OPTIONS or output.exists() or output.is_relative_to(parent):
        raise ValueError('Expected supported parameters and a fresh sibling directory')
    manifest=parent/'mixed_72_2_manifest.json'
    if hashlib.sha256(manifest.read_bytes()).hexdigest()!=PARENT_MANIFEST:
        raise ValueError('Expected the exact .72.2 final Gazebo stage')
    package=Path('src/osp_mission')
    for name,digest in json.loads(manifest.read_text())['sources'].items():
        if hashlib.sha256((parent/package/name).read_bytes()).hexdigest()!=digest:
            raise ValueError(f'Parent has changed: {name}')
    pause, angle=parameters[:2]
    complete_box = parameters[2:] == (True,)
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        ws=Path(temp)/'workspace'
        for name in ('src','frozen-config'):
            shutil.copytree(parent/name,ws/name,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
        for path in (*parent.glob('*.json'),*parent.glob('*.yaml')):
            shutil.copy2(path,ws/path.name)
        src=ws/package/'osp_mission'
        if pause!=BASE[0]:
            replace_once(src/'mission.py',
                '            self.scan_after=False; self.plan_after=self.now()+1.\n',
                f"            self.scan_after = False\n"
                f"            delay = {pause!r} if result.status == 4 and self.p('use_sim_time') else 1.\n"
                f"            self.plan_after = self.now() + delay\n")
        if angle:
            replace_once(src/'phased_hybrid.py',
                '        self.schedule.wall_lap.look_toward_wall = math.pi / 4 if low_fps else 0.\n',
                '        self.schedule.wall_lap.look_toward_wall = (math.pi / 4 if low_fps else\n'
                f"            math.radians({angle}) if owner.p('use_sim_time') else 0.)\n")
        changed = ['mission.py', 'phased_hybrid.py']
        if complete_box:
            patch = Path(__file__).resolve().with_name('completed_box.patch')
            subprocess.run(['patch', '--batch', '--fuzz=0', '-p1', '-i', str(patch)], cwd=ws/package, check=True)
            changed.extend(['center_wall.py', 'marked_boxes.py', 'wall_coverage_map.py'])
        (ws/'rotation_variant.json').write_text(json.dumps(dict(parent_manifest_sha256=PARENT_MANIFEST,
            successful_backup_settle_s=pause, gazebo_lap_yaw_toward_wall_deg=angle,
            complete_registered_box=complete_box, profile='Gazebo development only',files={name:hashlib.sha256((src/name).read_bytes()).hexdigest()
            for name in changed}),indent=2)+'\n')
        ws.rename(output)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('parent',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('backup_pause',type=float)
    p.add_argument('wall_yaw',type=int)
    p.add_argument('--complete-registered-box', action='store_true')
    a=p.parse_args()
    parameters = (a.backup_pause, a.wall_yaw)
    stage(a.parent, a.output, (*parameters, True) if a.complete_registered_box else parameters)
