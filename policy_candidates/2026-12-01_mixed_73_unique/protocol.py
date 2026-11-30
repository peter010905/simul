"""Versioned, disjoint Gazebo panel. The evaluator alone sees fixture truth."""
import json
import os
from pathlib import Path
from statistics import median

HASHES={
    '73.0':'533135b6f2c5e620700714d527b2854aa16fe4a8c26ff5ede815ab0bf8c04149',
    '73.1':'0c33786e043adce373f1c9a24600d08bbbc40cd86a0ddda1ea2fb2f974b38375',
    '73.2':'8b188a2068f6caa52563c662bdf11505dffeb5c223d114fad581f5c3f5fae50f',
    '73.3':'f0667008dd7c1313d3732012a973873b86110b214160c7bcaadf9de0e1c2acae',
    '73.4':'7dfec92c57b9d18839f68c3f95e72782195baf8cdb50ac9169328a866108761c',
    '73.5':'481bb7b410694db6b74cf8f4081bc7fea313f1f89db27f0ec1b1f1dba3967866',
    '73.6':'379d27ab983c2e0e23f0031adb9f9cae7c994877e80076499f76c36122ba2057',
    '73.7':'9fe688828d61e456ccafa351949d87598fe65f61916d9ffde05a5f153c0c4706',
    '73.8':'44b096a329585159e6e35fef3ca797b28e33d00db1285d02fe3e432d5489385f',
    '73.9':'9ffbcf59b253254b63151c27e2dead352bf5d2ff6a13b5e7620b0ca0b638d690',
    '73.10':'a81cf964097ffb6fc0f199e5e650b3158267081e8344acca315cfcdcb130cd52',
    '73.11':'b37705f11a45cc92efbcfba105a852f4443763b15eb36f763589d0ac606da9f2',
    '73.12':'6f554197ebb8376d3061e371430b7a70d0aa5fdbeb6e242f5c5f9d226fcd2470',
    '73.13':'4415331bfa78890f3b2f08c86aa7478145f342be9536e2992aade52be6d171f3',
    '73.14':'8d55aac7ac11f76d8aae90a675da837c6555260cb17b60841ed3579fbcec566c',
    '73.15':'4fee9056757088979b1a310822012e05731c039fc75b67e47b97ab0b95a24f59',
    '73.16':'1cd180b63e27a4b09489338ad436fcfb4acde26626073f73196781d7402c402b',
    '73.17':'097c70af4ed65bbc00b2475f316a987295d81ce333d8f8e41ebab39347dd3929',
    '73.18':'7d599db46b22b48a17a604e445687c295a343cb4cf106903d5d46313ae9ff0d4',
    '73.19':'2d5f15912ca5338e06a80068812e065c9a1ff4f7764bd81d794bbb99e70c8ec9',
    '73.20':'031c1c81f1128d232b94a8e1d6a1134fdc0fb0d67eab3ce1b3829d075aaa2b8e',
}
VERSIONS=tuple(v for v in HASHES if v not in ('73.6','73.8','73.10','73.13'))


def save(path, value):
    path=Path(path)
    tmp=path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    tmp.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    tmp.replace(path)


def initial(fixtures):
    jobs=[]
    for i in range(24):
        block,case=divmod(i,8)
        # Each eight-world block blends revisions; every revision gets each case exactly once.
        version=VERSIONS[(block+case//2)%3]
        host=('v100','vm')[(case+block)%2]
        jobs.append(job(fixtures,730001+i,host,version,'development'))
    return with_challengers(jobs,fixtures)


def with_challengers(jobs,fixtures):
    # Additional revisions use fresh cohorts; preserve every previously assigned seed.
    if any(j['phase']!='development' for j in jobs):
        return jobs
    merged=list(jobs)
    for version,first in [('73.3',730089),('73.4',730097),('73.5',730105),('73.7',730121),('73.9',730137),('73.11',730153),('73.12',730161),('73.14',730177),('73.15',730185),('73.16',730193),('73.17',730201),('73.18',730209),('73.19',730217),('73.20',730225)]:
        if any(j['version']==version for j in merged):
            continue
        for i in range(8):
            case=(i+{'73.11':4,'73.14':5,'73.15':2,'73.17':5,'73.18':5}.get(version,0))%8
            host=('v100','vm')[(case+int(version.split('.')[-1])+1)%2]
            merged.insert(2+3*i,job(fixtures,first+case,host,version,'development'))
    return merged


def job(fixtures,seed,host,version,phase):
    f=fixtures[str(seed)]
    return dict(seed=seed,host=host,version=version,phase=phase,profile=f['profile'],
                start=f['start'],world_sha256=f['world_sha256'],source_settings_sha256=HASHES[version])


def locked_panel(fixtures,version):
    return [job(fixtures,730001+i,('v100','vm')[(i+i//8)%2],version,
                'confirmation' if i<40 else 'blind') for i in range(24,56)]


def all_gates(row):
    return bool(row['strict_pass'] and row['raw_strict_pass'] and row['elapsed_sim_s']<=600
                and row['bumper_events']==0 and not row['unexpected_ids']
                and row['freeze_pct']<=15 and row['max_no_navigate_s']<=5)


def select(jobs, scores):
    groups={}
    for j in jobs:
        if j['phase']!='development':
            continue
        r=scores.get(str(j['seed']))
        if not r or r.get('infra_error'):
            return None
        if r['world_sha256']!=j['world_sha256'] or r['source_settings_sha256']!=j['source_settings_sha256']:
            raise ValueError('Unmatched scoring receipt')
        groups.setdefault(j['version'],[]).append((j['profile'],r))
    if not set(VERSIONS)<=set(groups) or any(len(g)!=8 or len({p for p,r in g})!=8 for g in groups.values()):
        return None
    def rank(version):
        rows=[r for _,r in groups[version]]
        return (sum(all_gates(r) for r in rows),sum(r['strict_pass'] and r['raw_strict_pass'] for r in rows),
                -sum(r['bumper_events'] for r in rows),-sum(len(r['unexpected_ids']) for r in rows),
                -max(r['elapsed_sim_s'] for r in rows),-median(r['elapsed_sim_s'] for r in rows),
                -tuple(HASHES).index(version))
    return max(groups,key=rank)
