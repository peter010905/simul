from bt_evidence import planner_retries


def test_recorded_fallback_requires_both_gates_and_distinct_action_instances():
    def row(name, status, uid=0):
        return dict(name=name, status=status, uid=uid, stamp=20.)
    fail=row('ComputePathToPose','FAILURE',4)
    gate=[row('ScriptCondition','SUCCESS'),row('WouldAPlannerRecoveryHelp','SUCCESS')]
    second=row('ComputePathToPose','SUCCESS',7)
    assert not planner_retries([fail,second])
    assert not planner_retries([fail,*gate,row('ComputePathToPose','SUCCESS',4)])
    assert not planner_retries([fail,*gate,row('NavigateWithReplanning','IDLE'),second])
    assert [r['secondary_result'] for r in planner_retries([fail,*gate,second])]==['SUCCESS']
    assert [r['secondary_result'] for r in planner_retries([fail,*gate,dict(second,status='FAILURE')])]==['FAILURE']
