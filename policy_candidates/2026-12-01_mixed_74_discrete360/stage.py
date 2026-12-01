"""Stage the Mixed .74 guard policy from the exact frozen Mixed .73.20 source."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
BASELINE = '031c1c81f1128d232b94a8e1d6a1134fdc0fb0d67eab3ce1b3829d075aaa2b8e'
VERSION = '1.5.2.74'
MODULES = ('discrete360', 'guard_geometry', 'guard_runtime', 'guard_hybrid', 'guard_detector')


def source_hash(path):
    parent = HERE.parent/'2026-12-01_mixed_73_unique/stage.py'
    spec = importlib.util.spec_from_file_location('mixed73_stage', parent)
    base = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(base)
    return base.source_hash(path)


def configure_hardware_launch(path):
    text = path.read_text()
    edits = {
        "executable='detector',": "executable='guard_detector' if value('planner')=='edge' else 'detector',",
        "'scan_topic':planning_scan,'policy_file'":
            "'scan_topic':planning_scan,'guard_raw_scan':raw_scan,'policy_file'",
    }
    for original, replacement in edits.items():
        if text.count(original) != 1:
            raise ValueError(f'Unexpected hardware launch source: {original}')
        text = text.replace(original, replacement)
    path.write_text(text)


def stage(parent, output, hardware=False):
    parent, output = parent.resolve(), output.resolve()
    if source_hash(parent) != BASELINE or output.exists() or parent in output.parents:
        raise ValueError('Mixed .74 needs the immutable Mixed .73.20 parent and a new sibling workspace')
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        work = Path(scratch)/'stage'
        work.mkdir()
        for p in parent.iterdir():
            if p.name in ('src', 'frozen-config'):
                shutil.copytree(p, work/p.name, ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache'))
            elif p.is_file() and p.suffix in ('.json', '.yaml'):
                shutil.copy2(p, work/p.name)
        package = work/'src/osp_mission/osp_mission'
        for mod in MODULES:
            shutil.copy2(HERE/f'{mod}.py', package/f'{mod}.py')
        patch = HERE/'mission_guard.patch'
        subprocess.run(['patch', '--batch', '--fuzz=0', '-p1', '-i', str(patch)], cwd=work, check=True)
        if hardware:
            configure_hardware_launch(work/'src/osp_mission/launch/hardware72.launch.py')
        protected = [p.relative_to(parent) for p in (parent/'src/osp_mission/config').rglob('*') if p.is_file()]
        protected += [Path('src/osp_mission/osp_mission')/name for name in ('detector.py','marker_pair.py',
                       'bearing_advance.py','marker_approach.py','lifecycle_readiness.py','transit_control.py')]
        for path in protected:
            if (parent/path).read_bytes() != (work/path).read_bytes():
                raise ValueError(f'Baseline asset changed: {path}')
        manifest = dict(version=VERSION, parent=BASELINE, changes={
            p: hashlib.sha256((HERE/p).read_bytes()).hexdigest() for p in (patch.name, *(f'{m}.py' for m in MODULES))
        })
        if hardware:
            manifest['profile'] = 'physical'
        (work/'mixed_74_manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        work.rename(output)
    return source_hash(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--hardware', action='store_true', help='Stage the separate TurtleBot4 launch entry point')
    args = parser.parse_args()
    print(stage(args.baseline, args.output, args.hardware))
