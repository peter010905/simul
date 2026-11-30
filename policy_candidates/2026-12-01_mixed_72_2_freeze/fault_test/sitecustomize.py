"""Simulation-only test adapter, opt-in and never installed in a mission workspace."""
import os
import sys
from pathlib import Path

if (os.environ.get('OSP_3802_FAULT_TEST') == '1' and Path(sys.argv[0]).name == 'mission'):
    from osp_mission.mission import Mission
    original_reason = Mission.readiness_reason

    def read_with_test_outage(self):
        lap = getattr(getattr(getattr(self, 'hybrid', None), 'schedule', None), 'wall_lap', None)
        now = self.now()
        if not hasattr(self,'fault_start') and (
                self.state == 'running' and self.goal_handle and getattr(self,'kind',None)=='nav' and
                lap and lap.active and lap.goal and not self.cancel_reason and not self.recovery_pending
                and now-self.action_start >= .5):
            # Only inject on an already translating approach, not a blocked or stationary start.
            if any(v>.10 for stamp,v,_ in self.motion.samples if now-stamp<.3):
                self.fault_start=now
                self.get_logger().warning(f'TEST ONLY lifecycle reply withheld at {now:.3f} entered={lap.entry is not None} stops={len(lap.normals)}')
        if hasattr(self,'fault_start') and 0<=now-self.fault_start<2.2:
            ready = self.nav2_state.ready
            self.nav2_state.ready=lambda:False
            try:
                return original_reason(self)
            finally:
                self.nav2_state.ready=ready
        return original_reason(self)

    Mission.readiness_reason=read_with_test_outage
