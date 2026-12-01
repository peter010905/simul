"""Summarize native Nav2 tree transitions around a failed primary planner call."""
import json
from pathlib import Path


def tree_records(message):
    timestamp = message.timestamp.sec + 1e-9 * message.timestamp.nanosec
    names = {'PrimaryNavFn', 'ComputePathToPose', 'ScriptCondition', 'WouldAPlannerRecoveryHelp',
             'ComputeOnObservedCostmap', 'NavigateWithReplanning', 'FollowPath'}
    return [dict(stamp=timestamp, name='ComputePathToPose' if event.node_name=='PrimaryNavFn' else event.node_name, uid=event.uid, status=event.current_status)
            for event in message.event_log if event.node_name in names]


def planner_retries(rows):
    failed = None
    selected_default = False
    recovery_allowed = False
    matches = []
    for row in rows:
        name, status = row['name'], row['status']
        if name == 'ComputePathToPose' and status in ('SUCCESS', 'FAILURE'):
            secondary = (failed is not None and selected_default and recovery_allowed
                         and failed['uid'] != row['uid'])
            if secondary:
                matches.append(dict(primary_failed_stamp_s=failed['stamp'], secondary_stamp_s=row['stamp'],
                                    primary_uid=failed['uid'], secondary_uid=row['uid'], secondary_result=status))
            failed = row if status == 'FAILURE' and not secondary else None
            selected_default = recovery_allowed = False
        elif name == 'ScriptCondition' and status == 'SUCCESS':
            selected_default = failed is not None
        elif name == 'WouldAPlannerRecoveryHelp' and status == 'SUCCESS':
            recovery_allowed = selected_default
        elif name == 'NavigateWithReplanning' and status in ('SUCCESS', 'FAILURE', 'IDLE'):
            failed = None
            selected_default = recovery_allowed = False
    return matches


def summarize(path):
    path = Path(path)
    if not path.is_file():
        return dict(captured=False)
    with path.open() as stream:
        rows = [json.loads(line) for line in stream if line.strip()]
    attempts = planner_retries(rows)
    return dict(captured=bool(rows), transitions=len(rows), confirmed_retries=len(attempts),
                secondary_paths=sum(row['secondary_result'] == 'SUCCESS' for row in attempts),
                retries=attempts)
