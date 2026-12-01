"""Create an immutable Gazebo candidate; match the native observer's provenance hash."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
BASE = '533135b6f2c5e620700714d527b2854aa16fe4a8c26ff5ede815ab0bf8c04149'
FROZEN_20 = '031c1c81f1128d232b94a8e1d6a1134fdc0fb0d67eab3ce1b3829d075aaa2b8e'
FROZEN_21 = 'fc65050b70d70a197dfad2917559aa22a822004a3f258ae02bc8e77d68597b6e'
SLAM = 'f014705463cdb13688294b5db57a2b3001ca1b9ee199f9a7f0de82283931a101'


def source_hash(ws):
    digest = hashlib.sha256()
    files = (set((ws/'src').rglob('*.py')) | set((ws/'src').rglob('*.yaml')) |
             set((ws/'frozen-config').rglob('*')) | set(ws.glob('*.json')))
    for path in sorted(f for f in files if f.is_file() and '__pycache__' not in f.parts):
        digest.update(str(path.relative_to(ws)).encode() + b'\0' + hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def stage(parent, out, version):
    parent, out = parent.resolve(), out.resolve()
    expected = {'1.5.2.73.21': FROZEN_20, '1.5.2.73.22': FROZEN_21}.get(version, BASE)
    if out.exists() or parent in out.parents or source_hash(parent) != expected:
        raise ValueError('Expected the matching frozen parent and a new sibling workspace')
    patches = {'1.5.2.73.22': ['wall_followup_recovery.patch'],
               '1.5.2.73.21': ['observed_recovery.patch'],'1.5.2.73.1': ['roster.patch'], '1.5.2.73.2': ['roster.patch', 'fresh_focus.patch'],
               '1.5.2.73.3': ['roster.patch', 'fresh_focus.patch', 'drive_clock.patch'],
               '1.5.2.73.4': ['roster.patch', 'fresh_focus.patch', 'drive_clock.patch', 'weak_wall_cost.patch'],
               '1.5.2.73.5': ['roster.patch', 'fresh_focus.patch', 'drive_clock.patch', 'weak_wall_cost.patch',
                              'adjacent_face.patch'],
               '1.5.2.73.6': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                              'adjacent_face.patch','wall_fairness.patch'],
               '1.5.2.73.7': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','close_retry.patch'],
               '1.5.2.73.8': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch'],
               '1.5.2.73.9': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch'],
               '1.5.2.73.10': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','start_departure.patch'],
               '1.5.2.73.11': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','low_obstacle_depth.patch'],
               '1.5.2.73.12': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','grazing_relook.patch'],
               '1.5.2.73.13': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','start_departure.patch','low_obstacle_depth.patch',
                               'grazing_relook.patch'],
               '1.5.2.73.14': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','low_obstacle_depth.patch','same_id_continue.patch'],
               '1.5.2.73.15': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','start_departure.patch','mapped_escape.patch'],
               '1.5.2.73.16': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','start_departure.patch','mapped_escape.patch','readable_settle.patch'],
               '1.5.2.73.17': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','low_obstacle_depth.patch','same_id_continue.patch','unserved_boxes.patch'],
               '1.5.2.73.18': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','low_obstacle_depth.patch','same_id_continue.patch','unserved_boxes.patch',
                               'wall_after_boxes.patch'],
               '1.5.2.73.19': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','low_obstacle_depth.patch','same_id_continue.patch','unserved_boxes.patch',
                               'wall_after_boxes.patch','post_backup_survey.patch'],
               '1.5.2.73.20': ['roster.patch','fresh_focus.patch','drive_clock.patch','weak_wall_cost.patch',
                               'adjacent_face.patch','wall_fairness.patch','close_retry.patch','lateral_relook.patch',
                               'planner_fallback.patch','low_obstacle_depth.patch','same_id_continue.patch','unserved_boxes.patch',
                               'wall_after_boxes.patch','post_backup_survey.patch','integrated_departure.patch','mapped_escape.patch']}[version]
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        ws = Path(tmp)/'stage'
        ws.mkdir()
        for path in parent.iterdir():
            if path.name in ('src', 'frozen-config'):
                shutil.copytree(path, ws/path.name, ignore=shutil.ignore_patterns('__pycache__','.pytest_cache'))
            elif path.suffix in ('.json','.yaml') and path.is_file():
                shutil.copy2(path, ws/path.name)
        for filename in patches:
            subprocess.run(['patch','--batch','--fuzz=0','-p1','-i',str(HERE/filename)],cwd=ws,check=True)
        if hashlib.sha256((ws/'src/osp_mission/config/slam.yaml').read_bytes()).hexdigest() != SLAM:
            raise ValueError('SLAM profile changed')
        for name in ('detector.py', 'marker_pair.py'):
            rel = Path('src/osp_mission/osp_mission')/name
            assert (parent/rel).read_bytes() == (ws/rel).read_bytes()
        manifest=dict(version=version,parent=expected,
                      patches={p:hashlib.sha256((HERE/p).read_bytes()).hexdigest() for p in patches})
        if 'planner_fallback.patch' in patches or version in ('1.5.2.73.21', '1.5.2.73.22'):
            asset='src/osp_mission/config/navigate_planner_fallback.xml'
            manifest['assets']={asset:hashlib.sha256((ws/asset).read_bytes()).hexdigest()}
        (ws/'mixed_73_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        ws.rename(out)
    return source_hash(out)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('parent',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('version',choices=['1.5.2.73.1','1.5.2.73.2','1.5.2.73.3','1.5.2.73.4','1.5.2.73.5','1.5.2.73.6','1.5.2.73.7','1.5.2.73.8','1.5.2.73.9','1.5.2.73.10','1.5.2.73.11','1.5.2.73.12','1.5.2.73.13','1.5.2.73.14','1.5.2.73.15','1.5.2.73.16','1.5.2.73.17','1.5.2.73.18','1.5.2.73.19','1.5.2.73.20','1.5.2.73.21','1.5.2.73.22'])
    a=p.parse_args()
    print(stage(a.parent,a.out,a.version))
