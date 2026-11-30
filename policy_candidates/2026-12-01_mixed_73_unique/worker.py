"""Restart-safe native Gazebo dispatch and scoring; one user service per host."""
import argparse
from collections import Counter
import csv
import math
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import time

from diagnose import diagnose
from episode_storage import GIB, mounted_runs, reserve, space, writable_target
from protocol import all_gates, save
from stage import source_hash


def call(argv, **kw):
    return subprocess.run(argv, check=True, text=True, **kw)


def startup_failure(root, observer_log):
    """Recognize the observed pre-mission Nav2 discovery failure from three independent logs."""
    if not observer_log.is_file() or not all((root/f).is_file() for f in ('failure.json','events.jsonl','launch.log')):
        return None
    events=(root/'events.jsonl').read_text()
    if any(json.loads(line).get('event')=='start_ack' for line in events.splitlines() if line.strip()):
        return None
    launch=(root/'launch.log').read_text(errors='replace')
    if ('Start was not acknowledged' in observer_log.read_text(errors='replace')
            and 'Exception when loading BT: Action server follow_path not available' in launch
            and 'Failed to bring up all requested nodes. Aborting bringup.' in launch):
        return 'Nav2 bringup failed before mission start: follow_path discovery timeout'
    return None


class Worker:
    def __init__(self, suite, host):
        self.suite=suite.resolve()
        self.host=host
        self.ops=self.suite/'ops'
        self.home=Path.home()
        self.docker_home=self.home/'osp-twin/home'
        self.vm=host=='vm'
        self.scores=self.suite/'scores'
        self.scores.mkdir(exist_ok=True)

    def at(self, p):
        return str(p) if self.vm else str(Path('/home/ubuntu')/p.relative_to(self.docker_home))

    def command(self,j,domain):
        seed=j['seed']
        trial=self.suite/'runs'/str(seed)
        base=self.home if self.vm else self.suite.parent
        stages = ('mixed722-escape-backup0','mixed73-r1-q','mixed73-r2-q','mixed73-r3','mixed73-r4','mixed73-r5','mixed73-r6','mixed73-r7','mixed73-r8','mixed73-r9','mixed73-r10','mixed73-r11-observed','mixed73-r12','mixed73-r13','mixed73-r14','mixed73-r15','mixed73-r16','mixed73-r17','mixed73-r18','mixed73-r19','mixed73-r20') if self.vm else ('stage-mixed73-r0','stage-mixed73-r1-q','stage-mixed73-r2-q','stage-mixed73-r3','stage-mixed73-r4','stage-mixed73-r5','stage-mixed73-r6','stage-mixed73-r7','stage-mixed73-r8','stage-mixed73-r9','stage-mixed73-r10','stage-mixed73-r11-observed','stage-mixed73-r12','stage-mixed73-r13','stage-mixed73-r14','stage-mixed73-r15','stage-mixed73-r16','stage-mixed73-r17','stage-mixed73-r18','stage-mixed73-r19','stage-mixed73-r20')
        ws=base/stages[int(j['version'].split('.')[1])]
        if source_hash(ws)!=j['source_settings_sha256']:
            raise ValueError(f'Frozen policy mismatch for {seed}')
        manifest=ws/'mixed_73_manifest.json'
        if manifest.is_file():
            for path,expected in json.loads(manifest.read_text()).get('assets',{}).items():
                if hashlib.sha256((ws/path).read_bytes()).hexdigest()!=expected:
                    raise ValueError(f'Frozen navigation asset mismatch for {seed}: {path}')
        script=base/('classroom-twin/code-v100/twin/trial.sh' if self.vm else 'code/twin/trial.sh')
        return ['bash',self.at(self.ops/'with_costmap_capture.sh'),self.at(script),
                self.at(self.suite/'fixtures'/f'seed-{seed}'),self.at(ws),self.at(trial),str(domain)]

    def docker(self, cpus):
        return ['docker','run','--network','none','--cpus',str(cpus),'--cpu-shares','256','--shm-size','1g',
                '-u','1000:1000','-e','HOME=/home/ubuntu','-v',str(self.docker_home)+':/home/ubuntu']

    def running(self):
        if self.vm:
            data=call(['systemctl','--user','list-units','--type=service','--state=active,activating',
                       '--plain','--no-legend','--no-pager'],capture_output=True).stdout
            return {line.split()[0].removesuffix('.service') for line in data.splitlines() if line.strip()}
        return set(call(['docker','ps','--format','{{.Names}}'],capture_output=True).stdout.splitlines())

    def name(self,seed):
        return ('mixed73-' if self.vm else 'osp-m73-')+str(seed)

    def free_domains(self, active):
        if not self.vm:
            return [175]*max(0,2-sum(n.startswith('osp-') for n in active))
        # trial.sh owns this kernel lock, including runs launched outside this service.
        import os
        runtime=Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))
        domains=[]
        for d in (174,175):
            if d==174 and 'mixed722-escape-other-anchors' in active:
                continue
            with (runtime/f'classroom-twin-domain-{d}.lock').open('a') as f:
                try:
                    fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError:
                    continue
                domains.append(d)
        return domains

    def launch(self,j,domain,overflow=None):
        seed=j['seed']
        scene=self.suite/'fixtures'/f'seed-{seed}'
        if hashlib.sha256((scene/'world/osp_studio.sdf').read_bytes()).hexdigest()!=j['world_sha256']:
            raise ValueError(f'Fixture mismatch for {seed}')
        cmd=self.command(j,domain)
        if overflow is not None:
            reserve(self.suite/'runs'/str(seed),overflow)
        if self.vm:
            cmd=['systemd-run','--user','--collect','--unit',self.name(seed),'--property=MemoryMax=4G',
                 '--property=MemorySwapMax=1G','--property=KillMode=control-group',
                 f'--property=StandardOutput=append:{self.ops}/{seed}.log',
                 f'--property=StandardError=append:{self.ops}/{seed}.log',*cmd]
        else:
            cmd=self.docker(12)+['-d','--rm','--name',self.name(seed),'osp-twin:jazzy','bash','-c',
                'log=$1; shift; exec "$@" >"$log" 2>&1','_',self.at(self.ops/f'{seed}.log'),*cmd]
        save(self.ops/f'admitted-{seed}.json',dict(time=time.time(),domain=domain,job=j,
                                                 storage='overflow' if overflow is not None else 'local'))
        try:
            call(cmd)
        except subprocess.CalledProcessError as exc:
            save(self.scores/f'{seed}.json',dict(seed=seed,host=self.host,version=j['version'],
                                               infra_error=f'Launcher exited {exc.returncode}'))

    def score(self,j):
        seed=j['seed']
        root=self.suite/'runs'/str(seed)
        evaluation=self.ops/'evaluate.py'
        scorer=self.ops/'score_episode.py'
        expected={evaluation:'4183d0860e5d15b8467a8ca36165163759efe8f1fb6db1c40c6a1070c65ab442',
                  scorer:'a90c580f090d944b471662d36bc41a491779d9cc6cbad98e126a73abfe8bbc4d'}
        for path,digest in expected.items():
            if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
                raise ValueError(f'Unrecognized evaluation source: {path.name}')
        cmd=['python3',self.at(evaluation),self.at(root),'--scorer',self.at(scorer)]
        if not self.vm:
            cmd=self.docker(1)+['--rm','osp-twin:jazzy',*cmd]
        score=json.loads(call(cmd,capture_output=True,timeout=360).stdout)
        if 'raw_registered_pose_witness' not in score or not isinstance(score.get('raw_strict_pass'),bool):
            raise ValueError('Missing independent post-registration pose verification')
        score['evaluator_sha256']=expected[evaluation]
        if any(score[k]!=j[k] for k in ('seed','world_sha256','source_settings_sha256')):
            raise ValueError(f'Observer provenance mismatch for {seed}')
        with (root/'headings.csv').open() as stream:
            first=next(csv.DictReader(stream))
        actual=[float(first[k]) for k in ('x','y','yaw_rad')]
        spawn=j['start']
        start_error=math.dist(actual[:2],(spawn['x'],spawn['y']))
        angle_error=abs(math.remainder(actual[2]-spawn['yaw'],2*math.pi))
        if start_error>.12 or angle_error>.15:
            raise ValueError(f'Observed start mismatch ({start_error:.3f} m, {angle_error:.3f} rad)')
        score.update(actual_start=actual,start_error_m=start_error,start_error_rad=angle_error)
        if abs(score['pose_covered_s']-score['elapsed_sim_s'])>2:
            raise ValueError(f'Incomplete movement trace for {seed}')
        score.update(host=self.host,phase=j['phase'],version=j['version'],profile=j['profile'],all_gates=all_gates(score))
        try:
            score['bottlenecks']=diagnose(root,self.suite/'fixtures'/f'seed-{seed}')
        except (OSError,ValueError,KeyError,IndexError,StopIteration) as exc:
            score['diagnostics_error']=str(exc)
        if root.is_symlink():
            score['episode_storage']='vm_overflow_ext4'
        save(self.scores/f'{seed}.json',score)

    def audit_next_delayed_registration(self):
        out=self.suite/'camera_replays'
        out.mkdir(exist_ok=True)
        for receipt in sorted(self.scores.glob('*.json')):
            dest=out/receipt.name
            if dest.exists():
                continue
            score=json.loads(receipt.read_text())
            if score.get('infra_error'):
                continue
            end=score['elapsed_sim_s']
            ids=[i for i in score['expected_ids'] if str(i) not in score['registered_s']
                 or score['registered_s'][str(i)]>=180]
            if not ids:
                continue
            seed=str(score['seed'])
            # Replenish simulation slots first. The mission never reads this independent replay.
            latest=max(score['registered_s'].get(str(i),end) for i in ids)
            workspace=(self.home if self.vm else self.suite.parent)/score['workspace']
            cmd=['nice','-n','12','python3',str(self.ops/'camera_replay.py'),str(self.suite/'runs'/seed),
                 str(self.suite/'fixtures'/('seed-'+seed)),str(workspace),*map(str,ids),
                 '--end',str(latest),'--through-registration',str(receipt)]
            replay=json.loads(call(cmd,capture_output=True,timeout=1800).stdout)
            save(dest,dict(replay,source_settings_sha256=score['source_settings_sha256'],
                           metrics_sha256=score['metrics_sha256'],world_sha256=score['world_sha256']))
            break

    def tick(self):
        overflow=mounted_runs(self.home) if self.vm else None
        local_free,overflow_free=space(self.suite),space(overflow)
        storage=writable_target(local_free,overflow,overflow_free)
        plan=json.loads((self.ops/'plan.json').read_text())
        jobs=[j for j in plan if j['host']==self.host]
        active=self.running()
        pending=[]
        info=[]
        scored_parent=False
        for j in jobs:
            seed=j['seed']
            root=self.suite/'runs'/str(seed)
            if (self.scores/f'{seed}.json').exists():
                continue
            if self.name(seed) in active:
                elapsed=None
                if (root/'headings.csv').exists():
                    with (root/'headings.csv').open('rb') as f:
                        f.seek(max(0,f.seek(0,2)-2048))
                        for line in reversed(f.read().splitlines()):
                            try:
                                elapsed=float(line.split(b',')[0])
                                break
                            except ValueError:
                                pass
                info.append(dict(seed=seed,elapsed=elapsed))
            elif (root/'metrics.json').is_file():
                try:
                    self.score(j)
                    scored_parent |= j['version'] in ('73.5','73.6','73.7','73.9')
                except (ValueError, KeyError, subprocess.SubprocessError) as exc:
                    detail=getattr(exc,'stderr',None) or str(exc)
                    save(self.scores/f'{seed}.json',dict(seed=seed,host=self.host,version=j['version'],
                         infra_error='Score unavailable',detail=str(detail)[-1200:]))
            elif root.exists() and time.time()-root.stat().st_mtime>60:
                save(self.scores/f'{seed}.json',dict(seed=seed,host=self.host,
                     infra_error=startup_failure(root,self.ops/f'{seed}.log') or 'Observer stopped without terminal metrics',
                     version=j['version']))
            elif root.is_symlink() and overflow is None and not root.exists():
                # The overflow medium can be unavailable while the guest is booting.
                continue
            elif not root.exists():
                admitted=self.ops/f'admitted-{seed}.json'
                if not admitted.exists():
                    pending.append(j)
                elif time.time()-admitted.stat().st_mtime>60:
                    save(self.scores/f'{seed}.json',dict(seed=seed,host=self.host,version=j['version'],
                         infra_error='No observer output after admission'))
        # Let the coordinator see a terminal parent receipt before filling its released slot.
        # Next tick still admits work if publication is slow or the candidate does not qualify.
        if not scored_parent and storage is not None:
            # Give newly admitted development revisions a first trial before repeating older revisions.
            attempts=Counter(j['version'] for j in jobs if (self.ops/f"admitted-{j['seed']}.json").exists())
            ready=[j for j in pending if (self.ops/('tested-'+j['version'])).exists()]
            for domain in self.free_domains(active):
                if not ready:
                    break
                if ready[0]['phase']=='development':
                    j=min(ready,key=lambda j:(attempts[j['version']],-int(j['version'].split('.')[-1])))
                else:
                    j=ready[0]
                ready.remove(j)
                self.launch(j,domain,overflow if storage=='overflow' else None)
                attempts[j['version']]+=1
                info.append(dict(seed=j['seed'],elapsed=None))
        save(self.ops/'live.json',dict(host=self.host,updated=time.time(),active=info,
                                        pending=len(pending),free_gib=round(local_free/GIB,2),
                                        overflow_gib=round(overflow_free/GIB,2),next_storage=storage))


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('suite',type=Path)
    a.add_argument('host',choices=('vm','v100'))
    a.add_argument('--camera-audit',action='store_true',help='Replay delayed registrations on a separate worker')
    opt=a.parse_args()
    worker=Worker(opt.suite,opt.host)
    task=worker.audit_next_delayed_registration if opt.camera_audit else worker.tick
    role='camera-audit' if opt.camera_audit else 'service'
    with (worker.ops/(role+'.lock')).open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        while True:
            try:
                task()
            except Exception as exc:
                print(repr(exc),flush=True)
                save(worker.ops/('last-camera-error.json' if opt.camera_audit else 'last-error.json'),dict(time=time.time(),error=repr(exc)))
            time.sleep(12)
