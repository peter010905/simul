from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from osp_mission.mission import Mission


def robot(sim=True):
    return NS(state='running', kind='nav', cancel_reason='no_progress_10s', action_generation=3,
              now=lambda:253.3, p=lambda _:sim, contact_pending=False, recovery_pending=False)


def complete_backup(node, status=4):
    Mission.send(node, Mock(), NS(), 'backup')
    Mission.completed(node, NS(result=lambda:NS(status=status)), node.action_generation)


def test_recorded_stall_backup_admits_one_immediate_plan_and_expires():
    node=robot()
    complete_backup(node)
    assert node.plan_after==253.3 and not node.scan_after
    assert Mission.defer_stall_survey(node,253.666,False,False)
    assert not Mission.defer_stall_survey(node,255.05,False,False)
    assert not Mission.defer_stall_survey(node,253.666,True,False)
    assert not Mission.defer_stall_survey(node,253.666,False,True)
    node.recovery_pending=True
    assert not Mission.defer_stall_survey(node,253.666,False,False)
    node.recovery_pending=False
    node.contact_pending=True
    assert not Mission.defer_stall_survey(node,253.666,False,False)


@pytest.mark.parametrize('reason,kind,sim,status', [
    ('no_progress_10s','nav',False,4), ('bump_contact','nav',True,4),
    ('no_progress_10s','spin',True,4), ('no_progress_10s','nav',True,6),
    ('','nav',True,4)])
def test_other_retreats_do_not_defer_camera_surveys(reason,kind,sim,status):
    node=robot(sim)
    node.cancel_reason=reason
    node.kind=kind
    complete_backup(node,status)
    assert not Mission.defer_stall_survey(node,253.666,False,False)
