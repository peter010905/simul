import json
from collections import Counter
from pathlib import Path

from coordinate import effective, next_plan
from protocol import HASHES, VERSIONS, all_gates, initial, locked_panel, select

F=json.loads((Path(__file__).parent/'fixtures.json').read_text())


def row(j):
    return dict(**{k:j[k] for k in ('seed','version','world_sha256','source_settings_sha256')},
                strict_pass=True,raw_strict_pass=True,elapsed_sim_s=200,freeze_pct=10,
                max_no_navigate_s=4,bumper_events=0,unexpected_ids=[])


def test_every_version_sees_each_profile_with_different_world_and_pose():
    assert len({p['world_sha256'] for p in F.values()}) == len(F)
    assert len({tuple(p['start'].values()) for p in F.values()}) == len(F)
    js=initial(F)
    assert len(set(j['seed'] for j in js))==8*len(VERSIONS)
    for v in VERSIONS:
        group=[j for j in js if j['version']==v]
        assert len(group)==len({j['profile'] for j in group})==8
        assert set(Counter(j['host'] for j in group).values())=={4}
    assert [(j['seed'],j['host'],j['version']) for j in js[:2]]==[(730001,'v100','73.0'),(730002,'vm','73.0')]


def test_freeze_and_no_goal_are_both_required_even_with_strict_success():
    r=row(initial(F)[0])
    assert all_gates(r)
    for field,bad in [('freeze_pct',15.01),('max_no_navigate_s',5.01),('bumper_events',1),
                      ('unexpected_ids',[0]),('raw_strict_pass',False),('elapsed_sim_s',600.1)]:
        assert not all_gates(dict(r,**{field:bad}))


def test_finalist_locked_before_holdout_and_no_partial_ranking():
    jobs=initial(F)
    scores={str(j['seed']):row(j) for j in jobs}
    assert select(jobs,{}) is None
    assert select(jobs,scores)==VERSIONS[0]
    for j in jobs:
        if j['version']!='73.2':
            scores[str(j['seed'])]['freeze_pct']=16.
    out=next_plan(jobs,scores,F)
    n=len(jobs)
    assert len(out)==n+32 and {j['version'] for j in out[n:]}=={'73.2'}
    assert len({j['seed'] for j in out})==n+32
    assert Counter(j['phase'] for j in out)==dict(development=n,confirmation=16,blind=16)
    assert next_plan(out,scores,F)==out


def test_infrastructure_replacement_spends_a_new_seed_in_same_case():
    js=initial(F)
    scores={'730001':dict(infra_error='Launcher exited 125')}
    out=next_plan(js,scores,F)
    assert len(out)==len(js)+1 and out[-1]['replaces']==730001
    for k in ('phase','profile','version','host'):
        assert out[0][k]==out[-1][k]
    pre='Nav2 bringup failed before mission start: follow_path discovery timeout'
    assert next_plan(js,{'730001':dict(infra_error=pre)},F)==out
    assert len(effective(out))==len(js) and next_plan(out,scores,F)==out
    assert next_plan(js,{'730001':dict(infra_error='Score unavailable')},F)==js


def test_wall_revision_needs_matching_scored_parent_failure_and_new_seeds():
    js=initial(F)
    parent=next(j for j in js if j['version']=='73.5')
    r=dict(row(parent),strict_pass=False,all_gates=False,bottlenecks={'repeated_wall_runs':[{'duration':60}]})
    scores={str(parent['seed']):r}
    new=next_plan(js,scores,F)
    assert len(new)==len(js)+8 and {j['version'] for j in new[-8:]}=={'73.6'}
    assert len({j['seed'] for j in new})==len(new)
    assert next_plan(new,scores,F)==new
    r['source_settings_sha256']='other'
    assert next_plan(js,scores,F)==js


def test_occlusion_candidate_requires_parent_arrival_on_a_missing_id():
    js=initial(F)
    later=next(j for j in js if j['version']=='73.5')
    wall=dict(row(later),strict_pass=False,all_gates=False,bottlenecks={'repeated_wall_runs':[{}]})
    js=next_plan(js,{str(later['seed']):wall},F)
    parent=next(j for j in js if j['version']=='73.6')
    r=dict(row(parent),strict_pass=False,bottlenecks={'missed_strong_arrivals':[{'id':100}]})
    out=next_plan(js,{str(parent['seed']):r},F)
    assert [j['seed'] for j in out[-8:]]==list(range(730129,730137))
    assert all(j['version']=='73.8' for j in out[-8:])
    assert next_plan(js,{str(parent['seed']):dict(r,strict_pass=True)},F)==js
    assert next_plan(js,{str(parent['seed']):dict(r,source_settings_sha256='different')},F)==js


def test_unknown_at_departure_needs_same_scored_parent_and_initial_goal_gap():
    jobs=initial(F)
    parent=next(j for j in jobs if j['version']=='73.9')
    samples=[dict(candidates=24,unknown_inside_departure_clearance=True)]*2
    r=dict(row(parent),no_navigate_over_5_s=[[0.,6.2]],bottlenecks={'initial_rejected_decisions':samples})
    def plan(record):
        return next_plan(jobs,{str(parent['seed']):record},F)
    assert [j['seed'] for j in plan(r)[-8:]]==list(range(730145,730153))
    assert plan(dict(r,no_navigate_over_5_s=[[20.,27.]]))==jobs
    assert plan(dict(r,bottlenecks={'initial_rejected_decisions':samples[:1]}))==jobs
    assert plan(dict(r,world_sha256='stale'))==jobs


def test_combined_version_requires_three_distinct_parent_runtime_witnesses():
    from coordinate import integration_witnesses
    from protocol import job
    jobs=initial(F)+[job(F,730145+i,('v100','vm')[i%2],'73.10','development') for i in range(8)]
    parents={v:next(j for j in jobs if j['version']==v) for v in ('73.10','73.11','73.12')}
    info={'73.10':{'checked_start_dispatches':1},'73.11':{'floor_depth':{'peak_cells':2}},
          '73.12':{'named_views':[{'used_measured_normal':True,'expected_id':True,'goal_face_incidence_deg':13.,
                                  'registered_before_next_choice_s':220.}]}}
    scores={str(j['seed']):dict(row(j),bottlenecks=info[v]) for v,j in parents.items()}
    assert len(integration_witnesses(jobs,scores))==3
    proposal=next_plan(jobs,scores,F)
    assert [j['seed'] for j in proposal[-8:]]==list(range(730169,730177))
    assert next_plan(proposal,scores,F)==proposal
    r=scores[str(parents['73.12']['seed'])]
    r['bottlenecks']['named_views'][0].pop('registered_before_next_choice_s')
    assert next_plan(jobs,scores,F)==jobs
    scores[str(parents['73.11']['seed'])]['strict_pass']=False
    assert set(integration_witnesses(jobs,scores))=={'73.10'}


def test_incident_counts_use_complete_camera_replay_and_keep_duplicate_ids_per_run_once():
    from report import incident_groups
    record=dict(expected_ids=[11,12,13],saved_ids=[13],elapsed_sim_s=600,bumper_events=0,strict_pass=False,
                raw_strict_pass=False,max_no_navigate_s=4.5,freeze_pct=15.01)
    cam=dict(missing_jpegs=0,targets={str(i):dict(body_front_2_2m_frames=0,supported_cue_frames=1,
                                                  analyzed_through_s=600) for i in (11,12)})
    result=incident_groups({'3':record,'7':{'infra_error':'prestart'}},{'3':cam})
    assert result==dict(freeze=[3],missing_front_view=[3],unregistered_cue=[3])
    cam['missing_jpegs']=1
    assert incident_groups({'3':record},{'3':cam})==dict(freeze=[3])


def test_missing_box_goal_requires_a_complete_matchable_trace_and_an_unsaved_id():
    from report import incident_groups
    views={'5':{'before_registration':[],'after_registration':[]},
           '7':{'before_registration':[2.], 'after_registration':[30.]}}
    def record(sync):
        return dict(saved_ids=[7],bottlenecks=dict(box_surface_choices=dict(
            synchronized=sync,interior_goals=3,by_marker=views)))
    grouped=incident_groups({'1':record(3),'2':record(2)}, {})
    assert grouped['missing_box_goal']==[1]
    assert grouped['registered_box_goal']==[1]
