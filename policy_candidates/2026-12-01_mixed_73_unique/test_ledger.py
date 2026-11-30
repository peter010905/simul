import json
import subprocess
import pytest
import ledger


def test_published_policy_hash_is_bound_to_the_release_commit(tmp_path):
    repo=tmp_path/'worktree'
    remote=tmp_path/'origin.git'
    def run(*args):
        return subprocess.run(['git',*map(str,args)],check=True,capture_output=True,text=True).stdout.strip()
    run('init','--bare',remote)
    run('init','-b','main',repo)
    def git(*args):
        return run('-C',repo,*args)
    git('config','user.name','simulation tests')
    git('config','user.email','simulation@example.invalid')
    git('remote','add','origin',remote)
    protocol=repo/ledger.REL.parent/'protocol.py'
    protocol.parent.mkdir(parents=True)
    digest='a'*64
    protocol.write_text(f"hashes = {{'73.999': '{digest}'}}\n")
    git('add','.')
    git('commit','-m','release new candidate')
    release=git('rev-parse','HEAD')
    git('push','-u','origin','main')
    git('switch','-c',ledger.BRANCH)
    job=dict(seed=9,version='73.999',source_settings_sha256=digest)
    r={'9':dict(seed=9,version=job['version'],strict_pass=False)}
    ledger.publish(repo,r,[job],{})
    p=repo/ledger.REL/'9.json'
    assert json.loads(p.read_text())['policy_git_commit']==release
    assert git('rev-parse','HEAD')==git('rev-parse','origin/'+ledger.BRANCH)
    # Subsequent scores cannot silently overwrite an original receipt.
    with pytest.raises(ValueError,match='Receipt changed'):
        ledger.publish(repo,{'9':dict(r['9'],strict_pass=True)},[job],{})
    with pytest.raises(ValueError,match='No published policy commit'):
        ledger.publish(repo,r,[dict(job,source_settings_sha256='b'*64)],{})
