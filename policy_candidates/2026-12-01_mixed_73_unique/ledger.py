"""Append terminal native results to the campaign's dedicated Git worktree."""
from pathlib import Path
import json
import subprocess

from protocol import save

REL=Path('policy_candidates/2026-12-01_mixed_73_unique/results')
BRANCH='results/mixed73-unique'
POLICY_COMMITS={'73.0': '3c27515fc06274671ea0374d77e29d943b78e4d3', '73.1': '3c27515fc06274671ea0374d77e29d943b78e4d3', '73.2': '3c27515fc06274671ea0374d77e29d943b78e4d3', '73.3': '25d52064e82c23af63d6f64dc1fa1ce814f59747', '73.4': '9db29b81a4b5c57b7256a405783a5a59b3d1da27', '73.5': '9db29b81a4b5c57b7256a405783a5a59b3d1da27'}
FIELDS=('seed','host','phase','version','profile','world_sha256','source_settings_sha256','actual_start',
        'strict_pass','raw_strict_pass','evaluator_sha256','all_gates','elapsed_sim_s','reason','saved_ids','unexpected_ids',
        'saved_errors_m','bumper_events','freeze_pct','max_no_navigate_s','raw_registered_pose_witness',
        'onboard_proof_s','metrics_sha256','infra_error','detail','bottlenecks','diagnostics_error','episode_storage')


def publish(worktree,scores,plan,versions):
    if not worktree.exists() or not scores:
        return
    def git(*args,check=True):
        return subprocess.run(['git','-C',str(worktree),*args],capture_output=True,text=True,check=check,timeout=45)
    if git('branch','--show-current').stdout.strip()!=BRANCH:
        raise RuntimeError('Unexpected results branch')
    dst=worktree/REL
    dst.mkdir(exist_ok=True)
    lookup={j['seed']:j for j in plan}
    published_versions = {}
    for s,r in scores.items():
        compact={k:r[k] for k in FIELDS if k in r}
        commit=POLICY_COMMITS.get(r['version'])
        if r['version'] in ('73.6','73.7','73.8','73.9','73.10','73.11','73.12','73.13','73.14','73.15','73.16'):
            patch={'73.6':'wall_fairness.patch','73.7':'close_retry.patch','73.8':'lateral_relook.patch','73.9':'planner_fallback.patch','73.10':'start_departure.patch','73.11':'low_obstacle_depth.patch','73.12':'grazing_relook.patch','73.13':'integrated-73.13.json','73.14':'same_id_continue.patch','73.15':'mapped_escape.patch','73.16':'readable_settle.patch'}[r['version']]
            commit=git('log','-1','--format=%H','--diff-filter=A','codex/mixed72-wall-recovery','--',
                       str(REL.parent/patch)).stdout.strip()
        if not commit:
            digest = lookup[int(s)]['source_settings_sha256']
            if digest not in published_versions:
                history = git('log','--reverse','--format=%H','-S',digest,'origin/main','--',
                              str(REL.parent/'protocol.py')).stdout.splitlines()
                if not history:
                    raise ValueError(f"No published policy commit contains the scheduled hash for {r['version']}")
                published_versions[digest] = history[0]
            commit = published_versions[digest]
        record=dict(assignment=lookup[int(s)],policy_git_commit=commit,receipt=compact)
        p=dst/(s+'.json')
        if p.exists():
            if json.loads(p.read_text())!=record:
                raise ValueError(f'Receipt changed for {s}; retain both and audit')
        else:
            save(p,record)
    index=dst/'summary.json'
    if not index.exists() or json.loads(index.read_text())!=versions:
        save(index,versions)
    git('add','--force','--',str(REL))
    if git('diff','--cached','--quiet','--',str(REL),check=False).returncode==1:
        git('commit','-m',f'Record {len(scores)} terminal Mixed 73 seed receipts','--',str(REL))
    last=worktree.parent/'last-pushed'
    head=git('rev-parse','HEAD').stdout.strip()
    if not last.exists() or last.read_text().strip()!=head:
        git('push','origin',f'HEAD:refs/heads/{BRANCH}')
        last.write_text(head+'\n')
