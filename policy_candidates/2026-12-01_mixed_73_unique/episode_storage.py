"""Optional second filesystem for new VM episodes, preserving every existing run."""
from pathlib import Path
import shutil
import subprocess

GIB = 1024**3


def mounted_runs(home):
    mount=home/'mixed73-overflow-native'
    if not mount.is_mount():
        backing_dir=home/'mixed73-overflow'
        image=backing_dir/'episodes.ext4'
        if not backing_dir.is_mount() or not image.is_file() or not mount.is_dir():
            return None
        label=subprocess.run(['blkid','-p','-s','LABEL','-o','value',str(image)],capture_output=True,text=True)
        if label.returncode or label.stdout.strip()!='mixed73-episodes':
            return None
        result=subprocess.run(['sudo','-n','mount','-o','loop,nosuid,nodev',str(image),str(mount)],
                              capture_output=True,timeout=15)
        if result.returncode and not mount.is_mount():
            return None
    runs=mount/'runs'
    return runs if runs.is_dir() and (mount/'.mixed73-campaign').is_file() else None


def writable_target(local_free, overflow, overflow_free):
    if local_free>=5*GIB:
        return 'local'
    if local_free>=GIB and overflow is not None and overflow_free>=GIB:
        return 'overflow'
    return 'local' if local_free>3*GIB else None


def reserve(root, overflow):
    dest=overflow/root.name
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(f'Existing overflow episode: {dest}')
    if not root.is_symlink():
        root.symlink_to(dest,target_is_directory=True)
    elif root.readlink()!=dest:
        raise FileExistsError(f'Unexpected episode link: {root}')


def space(path):
    return shutil.disk_usage(path).free if path is not None else 0
