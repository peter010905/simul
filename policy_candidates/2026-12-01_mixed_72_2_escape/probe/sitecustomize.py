"""Isolated Gazebo fixture. Select the recovery goal from the recorded failing inputs."""
import os
import sys
from pathlib import Path
if os.environ.get('OSP_ESCAPE_PROBE') == '1' and Path(sys.argv[0]).name == 'mission':
    import json
    import math
    import numpy as np
    from types import SimpleNamespace
    from rclpy.time import Time
    from osp_mission.mission import Mission
    from osp_mission.escape_route import EscapeRoutes, pose_of
    from osp_mission._r32_navigation_core import Grid
    from tf2_ros import TransformException
    original_tick = Mission.tick
    original_completed = Mission.completed
    folder = Path(os.environ['OSP_ESCAPE_PROBE_ROOT'])

    def tick(self):
        if self.state != 'running':
            return original_tick(self)
        if getattr(self,'probe_started',False):
            # Nav2 owns the motion. Normal contact callbacks are still subscribed.
            if self.now()-self.probe_start > 15. and self.goal_handle and not self.cancel_reason:
                self.cancel_action('operator_stop')
            return
        self.nav2_state.poll()
        if self.readiness_reason():
            return
        try:
            current = pose_of(self.tf.lookup_transform(self.p('map_frame'),self.p('base_frame'),Time()))
        except TransformException:
            return
        with np.load(folder/'failed-3802-live-inputs.npz') as z:
            def grid(k):return Grid(z[k],float(z[k+'_res']),z[k+'_origin'])
            scan = SimpleNamespace(ranges=z['ranges'],angle_min=z['spec'][0],angle_increment=z['spec'][1],range_min=z['spec'][2],range_max=z['spec'][3])
            _, heading, _, _ = EscapeRoutes().select(grid('global'),grid('local'),z['pose'],z['odom_pose'],z['odom_pose'],scan,z['laser'],.6,.9,math.radians(15))
            heading = current[2] + (heading - z['pose'][2])
        pt = current[:2] + .6*np.array([math.cos(heading),math.sin(heading)])
        self.probe_started = True
        self.probe_start = self.now()
        self.get_logger().info(f'Isolated recovery proof, dispatch at {self.probe_start:.3f} to {pt}')
        self.send_open_escape(*pt,heading,use_recovery_grid=True)

    def completed(self,future,generation=None):
        if not getattr(self,'probe_started',False):
            return original_completed(self,future,generation)
        code = future.result().status
        original_completed(self,future,generation)
        (folder/'gazebo-action.json').write_text(json.dumps(dict(status=code,start_sim=self.probe_start,end_sim=self.now())))
        self.finish('recovery_probe_complete')
    Mission.tick=tick
    Mission.completed=completed
