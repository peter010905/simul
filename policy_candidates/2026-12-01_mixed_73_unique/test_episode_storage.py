from pathlib import Path
import pytest

from episode_storage import GIB, reserve, writable_target


def test_only_new_episodes_use_the_overflow_and_observer_owns_directory_creation(tmp_path):
    local=tmp_path/'local';external=tmp_path/'extra';local.mkdir();external.mkdir()
    target=local/'10'
    assert writable_target(7*GIB,external,5*GIB)=='local'
    assert writable_target(4*GIB,external,5*GIB)=='overflow'
    assert writable_target(4*GIB,None,0)=='local'
    assert writable_target(2*GIB,None,0) is None
    assert writable_target(GIB//2,external,5*GIB) is None
    reserve(target,external)
    assert not target.exists() and target.resolve()==external/'10'
    target.resolve().mkdir()
    (target/'metrics.json').write_text('original')
    with pytest.raises(FileExistsError):
        reserve(target,external)
    assert (external/'10/metrics.json').read_text()=='original'
