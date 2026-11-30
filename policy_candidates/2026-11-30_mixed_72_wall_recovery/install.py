"""Install Mixed .72 beside a frozen .71.2 ROS workspace, without building or launching it."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
PKG = Path('src/osp_mission')


def verify(root, files):
    for name, expected in files.items():
        path = root / PKG / name
        actual = hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
        if actual != expected:
            raise ValueError(f'Unexpected source at {name}: {actual}')


def install(parent, output, hardware=False):
    parent, output = parent.resolve(), output.resolve()
    if output.exists() or output.is_relative_to(parent):
        raise ValueError('Select a new workspace outside the frozen parent')
    if json.loads((parent/'mixed_71_2_manifest.json').read_text())['version'] != '1.5.2.71.2':
        raise ValueError('Expected frozen Mixed .71.2')
    sources = json.loads((HERE/'sources.json').read_text())
    verify(parent,sources['parent'])
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp)/'workspace'
        for name in ('src','frozen-config'):
            shutil.copytree(parent/name,stage/name,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
        for f in [*parent.glob('*.json'),*parent.glob('*.yaml')]:
            shutil.copy2(f,stage/f.name)
        subprocess.run(['patch','-p1','--batch','--fuzz=0','-i',str(HERE/'candidate.patch')],
                       cwd=stage/PKG,check=True)
        verify(stage,sources['candidate'])
        target = 'candidate'
        if hardware:
            subprocess.run(['patch','-p1','--batch','--fuzz=0','-i',str(HERE/'hardware_archive.patch')],
                           cwd=stage/PKG,check=True)
            target = 'hardware'
            verify(stage,sources[target])
        (stage/'mixed_72_manifest.json').write_text(json.dumps(dict(version='1.5.2.72',
            parent='1.5.2.71.2',profile='physical' if hardware else 'gazebo',sources=sources[target]),indent=2)+'\n')
        stage.rename(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('parent',type=Path)
    parser.add_argument('destination',type=Path)
    parser.add_argument('--hardware',action='store_true',
                        help='Include archive-only rays for resolved high-resolution distant prints')
    args = parser.parse_args()
    install(args.parent,args.destination,args.hardware)
