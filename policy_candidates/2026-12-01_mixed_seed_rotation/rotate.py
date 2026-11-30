"""Alternate paired Gazebo runs, qualify candidates, and resume from a durable ledger."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import shutil
import statistics
import subprocess
import time

from stage_variant import BASE, OPTIONS, PARENT_MANIFEST, label, stage

SEEDS = tuple(range(3803,3813))
ANCHORS = (3701,3801,3802)
PARENT = 'stage-mixed72-2-freeze-handoff'


def save(path, value):
    temp=path.with_suffix('.tmp')
    temp.write_text(json.dumps(value,indent=2,ensure_ascii=False)+'\n')
    temp.replace(path)


def passes(row):
    return (row['strict_pass'] and row['raw_strict_pass'] and row['max_no_navigate_s']<=5.
            and row['freeze_pct']<=15. and row['elapsed_sim_s']<=(300. if row['seed']==3701 else 600.))


def qualifies(pairs):
    """Both held-out cases must pass; reward a recovered failure or a measurable Pareto improvement."""
    if len(pairs)<2 or not all(passes(after) for before,after in pairs):
        return False
    if not all(passes(before) for before,after in pairs):
        return True
    seconds=statistics.mean(after['elapsed_sim_s']-before['elapsed_sim_s'] for before,after in pairs)
    freeze=statistics.mean(after['freeze_pct']-before['freeze_pct'] for before,after in pairs)
    return (seconds<=-5. and freeze<=0.) or (freeze<=-1. and seconds<=0.)


def failed_anchor(evidence, candidate, fixtures):
    for row in evidence:
        if (row['source_settings_sha256'] != candidate['source_settings_sha256']
                or row['seed'] not in ANCHORS or passes(row)):
            continue
        world = fixtures / f"seed-{row['seed']}" / 'world/osp_studio.sdf'
        if hashlib.sha256(world.read_bytes()).hexdigest() == row['world_sha256']:
            return row
    return None


def proposal(current, index):
    # Always compare to the current incumbent, never select on unpaired raw times.
    values=[v for v in OPTIONS if v!=current]
    return values[index%len(values)]


class IncompleteEpisode(RuntimeError):
    pass


class Campaign:
    def __init__(self,home,scorer_dir):
        self.home=home.resolve()
        self.root=self.home/'classroom-twin'
        self.out=self.root/'mixed722-rotation'
        self.out.mkdir(exist_ok=True)
        self.tools=scorer_dir.resolve()
        if not self.tools.is_relative_to(self.home):
            raise ValueError('Evaluator must be available in the isolated container mount')
        if hashlib.sha256((self.root/PARENT/'mixed_72_2_manifest.json').read_bytes()).hexdigest()!=PARENT_MANIFEST:
            raise ValueError('Unexpected parent workspace')
        self.state_path=self.out/'state.json'
        self.state=(json.loads(self.state_path.read_text()) if self.state_path.exists()
                    else dict(round=0,incumbent=list(BASE),promotion_count=0,proposal_index=0))
        self.round=self.state['round']

    def container_path(self,path):
        return '/home/ubuntu/'+str(path.relative_to(self.home))

    def status(self,phase,**values):
        save(self.out/'status.json',dict(updated_epoch=time.time(),round=self.round,
             incumbent=self.state['incumbent'],phase=phase,**values))

    def docker(self,argv,*,name=None,cpus=1,stdout=None):
        command=['docker','run','--rm','--network','none','--cpus',str(cpus),'--cpu-shares','256',
                 '--shm-size','1g','-u','1000:1000','-e','HOME=/home/ubuntu',
                 '-v',str(self.home)+':/home/ubuntu']
        if name:command+=['--name',name]
        subprocess.run(command+['osp-twin:jazzy',*argv],stdout=stdout,check=True)

    def workspace(self,values):
        parent=self.root/PARENT
        if values==BASE:
            return parent
        ws=self.root/('stage-mixed722-rotation-'+label(values))
        if not ws.exists():
            stage(parent,ws,values)
        manifest=json.loads((ws/'rotation_variant.json').read_text())
        if (manifest['parent_manifest_sha256']!=PARENT_MANIFEST or
                (manifest['successful_backup_settle_s'],manifest['gazebo_lap_yaw_toward_wall_deg'])!=values[:2] or
                bool(manifest.get('complete_registered_box')) != (values[2:] == (True,))):
            raise ValueError('Existing variant manifest does not match the proposed trial')
        for name,digest in manifest['files'].items():
            if hashlib.sha256((ws/'src/osp_mission/osp_mission'/name).read_bytes()).hexdigest()!=digest:
                raise ValueError(f'Unexpected staged source {ws}/{name}')
        if not (ws/'rotation_build_ok').exists():
            self.status('build',variant=label(values))
            tests = [self.container_path(self.tools/'test_freeze_recovery.py')]
            if manifest.get('complete_registered_box'):
                tests.append(self.container_path(self.tools/'test_box_completion.py'))
            with (self.out/(label(values)+'-build.log')).open('a') as log:
                self.docker(['bash','-c','set -e; cd "$1"; source /opt/ros/jazzy/setup.bash; colcon build --symlink-install --packages-select osp_mission; source install/setup.bash; shift; python3 -m pytest -q "$@"',
                             '_',self.container_path(ws),*tests],cpus=4,stdout=log)
            (ws/'rotation_build_ok').touch()
        return ws

    def slot(self):
        while True:
            active=subprocess.check_output(['docker','ps','--format','{{.Names}}'],text=True).splitlines()
            free=shutil.disk_usage(self.root).free
            if free>=4*1024**3 and sum(n.startswith('osp-') for n in active)<2:
                return
            self.status('waiting_for_capacity',free_gib=round(free/1024**3,1))
            time.sleep(30)

    def run(self,seed,values,role):
        tag=f'r{self.round:05d}-{role}-{seed}-{label(values)}'
        output=self.out/(tag+'.json')
        if output.is_file():
            return json.loads(output.read_text())
        ws=self.workspace(values)
        # The bootstrap incumbent was launched before the service; adopt its original output.
        bootstrap=self.round==0 and seed==3803 and role=='incumbent' and values==BASE
        for attempt in range(3):
            trial=(self.root/'trial-track-rand-3803-mixed72-2-rotation-base' if bootstrap and attempt==0
                   else self.root/f'trial-mixed722-{tag}-a{attempt}')
            name=f'osp-m722-{tag}-a{attempt}'
            self.status('evaluation',seed=seed,role=role,variant=label(values),trial=trial.name)
            if not trial.exists():
                self.slot()
                self.status('evaluation',seed=seed,role=role,variant=label(values),trial=trial.name)
                if bootstrap and attempt==0:
                    raise RuntimeError('Expected existing bootstrap trial')
                with (self.out/(trial.name+'.log')).open('a') as log:
                    try:
                        self.docker(['bash',self.container_path(self.root/'code/twin/trial.sh'),
                                     self.container_path(self.root/'random-room'/f'seed-{seed}'),self.container_path(ws),
                                     self.container_path(trial),'174'],name=name,cpus=12,stdout=log)
                    except subprocess.CalledProcessError:
                        if not trial.exists():
                            raise
            # An interrupted controller can reattach to an extant episode.
            while not (trial/'metrics.json').exists() and not (trial/'failure.json').exists():
                running=subprocess.check_output(['docker','ps','--format','{{.Names}}'],text=True).splitlines()
                if not any(n==name or bootstrap and attempt==0 and n.startswith('osp-3803-mixed72-2-rotation-base-') for n in running):
                    break
                time.sleep(20)
            if not (trial/'metrics.json').is_file():
                continue
            temp=output.with_suffix('.scoring')
            with temp.open('w') as stream:
                self.docker(['python3',self.container_path(self.tools/'evaluate.py'),self.container_path(trial),
                             '--scorer',self.container_path(self.tools/'score_episode.py')],stdout=stream)
            row=json.loads(temp.read_text())
            start=next(json.loads(l) for l in (trial/'events.jsonl').read_text().splitlines()
                       if json.loads(l)['event']=='start_ack')
            row.update(trial=trial.name,variant=label(values),start_xy=start['pose'][:2],
                       fixture_sha256=hashlib.sha256((self.root/'random-room'/f'seed-{seed}'/'scene.json').read_bytes()).hexdigest())
            save(output,row)
            temp.unlink(missing_ok=True)
            return row
        raise IncompleteEpisode(f'Three incomplete infrastructure attempts for {tag}')

    def step(self):
        incumbent=tuple(self.state['incumbent'])
        option=proposal(incumbent,self.state['proposal_index'])
        seeds=[SEEDS[(2*self.round+i)%len(SEEDS)] for i in range(2)]
        pairs=[]
        for seed in seeds:
            before=self.run(seed,incumbent,'incumbent')
            after=self.run(seed,option,'challenger')
            if (before['fixture_sha256']!=after['fixture_sha256'] or before['world_sha256']!=after['world_sha256']
                    or sum((x-y)**2 for x,y in zip(before['start_xy'],after['start_xy']))>.01**2):
                raise ValueError(f'Paired world or start mismatch at seed {seed}')
            pairs.append((before,after))
        evidence = json.loads((self.tools/'failed_anchors.json').read_text())
        known_failure = failed_anchor(evidence, pairs[0][1], self.root/'random-room')
        matched=qualifies(pairs)
        anchors=[]
        if matched and known_failure is None:
            for seed in ANCHORS:
                anchors.append(self.run(seed,option,'anchor'))
                if not passes(anchors[-1]):
                    break
        promote=matched and len(anchors)==len(ANCHORS) and all(map(passes,anchors))
        save(self.out/f'round-{self.round:05d}.json',dict(round=self.round,prior=incumbent,candidate=option,
             seeds=seeds,pairs=[[b['trial'],a['trial']] for b,a in pairs],heldout_qualified=matched,
             anchors=[a['trial'] for a in anchors],known_failed_anchor=known_failure,promoted=promote))
        self.round+=1
        self.state=dict(round=self.round,incumbent=list(option if promote else incumbent),
                        promotion_count=self.state['promotion_count']+int(promote),
                        proposal_index=0 if promote else self.state['proposal_index']+1)
        save(self.state_path,self.state)
        self.status('next_round')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('home',type=Path,help='Host directory mounted as /home/ubuntu in the Gazebo container')
    p.add_argument('evaluator',type=Path)
    args=p.parse_args()
    campaign=Campaign(args.home,args.evaluator)
    with (campaign.out/'controller.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        while True:
            try:
                campaign.step()
            except IncompleteEpisode as exc:
                save(campaign.out/f'round-{campaign.round:05d}.json',
                     dict(round=campaign.round,promoted=False,infrastructure_error=str(exc)))
                campaign.round+=1
                campaign.state['round']=campaign.round
                save(campaign.state_path,campaign.state)
                campaign.status('infrastructure_retry_on_new_seed',detail=str(exc))
                time.sleep(30)
