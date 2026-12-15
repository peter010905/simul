"""Execute fast sector guard scans and bounded, collision-checked recovery with Nav2."""
import math

import numpy as np
from nav2_msgs.action import BackUp, DriveOnHeading, Spin
from nav2_msgs.msg import BehaviorTreeLog
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import TransformException

from osp_mission.guard_geometry import RegistrationHold, RecoveryWatch, ScanSweep, clear_window, open_heading
from osp_mission.discrete360 import odom_xy
from osp_mission.escape_route import pose_of


class GuardRuntime:
    def __init__(self, owner, planner):
        self.owner, self.planner = owner, planner
        self.sweep = ScanSweep()
        self.hold = RegistrationHold()
        self.watch = RecoveryWatch()
        self.startup = True
        self.guard_point = None
        self.progress = None
        self.clear = [owner.create_client(ClearEntireCostmap, f'{n}_costmap/clear_entirely_{n}_costmap')
                      for n in ('global', 'local')]
        self.drive = ActionClient(owner, DriveOnHeading, 'drive_on_heading')
        owner.create_subscription(BehaviorTreeLog, 'behavior_tree_log', self.nav_events, 50)
        owner.create_subscription(LaserScan, owner.p('guard_raw_scan'), self.raw_scan, qos_profile_sensor_data)
        self.stop_signal = owner.create_publisher(Bool, 'mission/guard_camera_stop', 5)
        self.laser = None
        self.phase = None
        self.attempt = -math.inf
        self.requests = ()
        self.failed_plan = False
        self._tried_backup = False
        self._tried_escape = False

    def raw_scan(self, message):
        m = self.owner
        stamp = Time.from_msg(message.header.stamp)
        if not -.1 <= m.clock_seconds()-stamp.nanoseconds/1e9 <= .75:
            return
        try:
            pose = pose_of(m.tf.lookup_transform(m.p('base_frame'), message.header.frame_id, stamp))
        except TransformException:
            return
        if self.laser is not None and stamp.nanoseconds/1e9 <= self.laser[2]:
            return
        self.laser = message, pose[2], stamp.nanoseconds/1e9
        if m.state == 'running' and (m.pending or m.goal_handle):
            kind = getattr(m, 'kind', '')
            if kind == 'guard_escape' and not self.front_clear(.30):
                m.cancel_action('guard_lidar_stop')
                m.zero()
            elif kind == 'guard_backup' and not self.rear_clear(.30):
                m.cancel_action('guard_lidar_stop')
                m.zero()

    def front_clear(self, distance):
        if self.laser is None:
            return False
        scan, yaw, stamp = self.laser
        return (0. <= self.owner.clock_seconds()-stamp <= .75
                and clear_window(scan, yaw, 0., distance))

    def rear_clear(self, distance):
        if self.laser is None:
            return False
        scan, yaw, stamp = self.laser
        return (0. <= self.owner.clock_seconds()-stamp <= .75
                and clear_window(scan, yaw, math.pi, distance))

    def nav_events(self, msg):
        m = self.owner
        if (m.state != 'running' or getattr(m, 'kind', '') != 'nav'
                or msg.timestamp.sec + msg.timestamp.nanosec/1e9 < m.action_start):
            return
        for event in msg.event_log:
            if event.node_name in ('PrimaryNavFn', 'ComputePathToPose', 'ComputeOnObservedCostmap'):
                if event.current_status == 'FAILURE':
                    self.failed_plan = True

    def dispatch(self, goal, pose_odom):
        self.progress = None
        self.failed_plan = False
        timeout = 6.5 if (goal and 'guard_mode' in goal) else 10.0
        now = self.owner.now()
        pt = tuple(pose_odom)
        self.progress = (pt, now, timeout, pt, now, 0.0)

    def position(self, xy, now):
        m = self.owner
        busy = m.pending or m.goal_handle
        self.watch.observe(xy, now)
        if self.phase == 'retry' and self.watch.last_progress == now and not self.watch.failures:
            self.phase = None
        if not (self.progress and busy and m.kind == 'nav' and not m.cancel_reason):
            return
        anchor, since, timeout, start_xy, start_t, max_disp = self.progress
        max_disp = max(max_disp, math.dist(xy, start_xy))
        oscillating = (now - start_t >= 12.0 and max_disp < 0.45)
        self.progress = (anchor, since, timeout, start_xy, start_t, max_disp)
        if not oscillating and math.dist(xy, anchor) >= .20:
            self.progress = (xy, now, timeout, start_xy, start_t, max_disp)
        elif oscillating or now - since >= timeout:
            goal = getattr(m, 'inspection_goal', None)
            if goal and 'guard_odom' in goal:
                self.planner.reject(goal['guard_odom'], now-m.started)
                abort_xy = goal['guard_odom']
            elif goal and 'x' in goal and 'y' in goal:
                abort_xy = (goal['x'], goal['y'])
            else:
                abort_xy = xy
            self.watch.abort(abort_xy)
            if self.phase == 'retry':
                self.phase = 'escape'
            if self.startup and self.watch.due(now):
                self.startup = False
            m.cancel_action('guard_no_progress')
            m.zero()
            self.progress = None

    def _current_map_pose(self):
        m = self.owner
        try:
            return pose_of(m.tf.lookup_transform(m.p('map_frame'), m.p('base_frame'), Time()))
        except TransformException:
            return None

    def nav_result(self, status, reason, goal):
        m = self.owner
        if status == 4:
            self.watch.failures.clear()
            self.watch.consecutive_aborts = 0
            if self.phase == 'retry':
                self.phase = None
        if status == 6 and goal and reason not in ('nav2_unavailable', 'bump_contact', 'registered_marker', 'marker_hint'):
            xy = goal.get('guard_odom') or (goal['x'], goal['y'])
            self.watch.abort(xy)
            if self.phase == 'retry':
                self.phase = 'escape'
            if self.startup and self.watch.due(m.now()):
                self.startup = False
        if goal and 'guard_mode' in goal:
            self.progress = None
            if status == 4:
                # Recompute live unseen sector at arrival so surfaces already viewed
                # during transit are NOT re-scanned with a full 360° spin.
                pose = self._current_map_pose()
                if pose is not None:
                    width, center_yaw, count = self.planner.unseen_sector(pose)
                    yaw_err = math.remainder(center_yaw - pose[2], math.tau)
                    if count == 0:
                        self.guard_point = goal['guard_odom']
                        self.planner.begin_scan()
                        self.sweep.begin(m.now(), m.rate.fps, True, 0.,
                                         getattr(m, 'inspection_camera', (0., math.radians(65)))[1],
                                         yaw_error=0., startup=False)
                        self.planner.end_scan(True, self.guard_point, True)
                        self.planner.reject(self.guard_point, m.now() - m.started)
                        self.watch.reset_progress(m.now())
                        m.get_logger().info(
                            f'Guard scan skipped at {self.guard_point}: 0 unseen bins '
                            f'(metrics={self.metrics()})'
                        )
                        return
                    self.begin_scan(goal['guard_odom'], True, width, yaw_error=yaw_err, startup=False)
                else:
                    # Frontier guards entering unmapped alcoves execute a fast continuous 360 deg sweep.
                    self.begin_scan(goal['guard_odom'], False, math.tau, startup=False)
            elif status == 6 or reason == 'bump_contact':
                self.planner.reject(goal['guard_odom'], m.now()-m.started)

    def set_hold(self, new_targets):
        m = self.owner
        if not new_targets:
            return
        self.interrupt_scan()
        checking_guard = 'guard_mode' in (m.inspection_goal or {}) or getattr(m, 'kind', '') == 'guard_spin'
        if checking_guard and (m.pending or m.goal_handle):
            m.cancel_action('registered_marker')
        nearby = self.near_ids(new_targets)
        self.hold.add(nearby or ())

    def near_ids(self, ids):
        m = self.owner
        try:
            xy = pose_of(m.tf.lookup_transform(m.p('map_frame'), m.p('base_frame'), Time()))[:2]
        except TransformException:
            return None
        return {i for i in ids if i in m.targets and math.dist(xy, m.targets[i]) <= 1.38}

    def hold_tick(self, now):
        m = self.owner
        if not self.hold.active:
            return False
        busy = bool(m.pending or m.goal_handle)
        if busy and not m.cancel_reason:
            m.cancel_action('registered_marker')
        m.zero()
        nearby = self.near_ids(self.hold.ids)
        if nearby is not None:
            self.hold.tick(now, busy, nearby)
        return True

    def metrics(self):
        return {**self.planner.metrics(), **self.sweep.metrics()}

    def begin_scan(self, point_odom, narrow=False, width=math.tau, *, yaw_error=0., startup=False):
        m = self.owner
        hfov = getattr(m, 'inspection_camera', (0., math.radians(65)))[1]
        self.guard_point = point_odom
        self.sweep.begin(m.now(), m.rate.fps, narrow, width, hfov, yaw_error=yaw_error, startup=startup)
        self.planner.begin_scan()
        m.get_logger().info(
            f'Guard scan start ({self.sweep.kind}, width={math.degrees(width):.0f} deg, '
            f'turns={[round(math.degrees(t)) for t in self.sweep.turns]})'
        )

    def frame(self, now):
        self.sweep.frame(now)

    def interrupt_scan(self):
        if self.sweep.active:
            self.sweep.active = False
            self.stop_signal.publish(Bool(data=False))
            self.planner.end_scan(False, None, False)

    def scan_tick(self, pose_odom):
        m = self.owner
        if self.startup:
            self.startup = False
            # Requirement #1: full 360° continuous scan once at start position.
            self.begin_scan(pose_odom, narrow=False, width=math.tau, startup=True)
        if not self.sweep.active:
            return False
        m.zero()
        action, angle = self.sweep.step(m.now())
        self.stop_signal.publish(Bool(data=action == 'hold'))
        if action in ('hold', 'rotate'):
            self.watch.reset_progress(m.now())
        if action == 'finish':
            self.watch.reset_progress(m.now())
            self.planner.end_scan(True, self.guard_point, True)
            m.get_logger().info(
                f'Guard scan finished ({self.sweep.kind}) at {self.guard_point}: '
                f'{len(self.planner.seen)} surface bins seen, metrics={self.metrics()}'
            )
        elif action == 'failed':
            self.interrupt_scan()
            self.planner.end_scan(False, None, False)
            self.planner.reject(self.guard_point, m.now()-m.started)
        elif action == 'rotate':
            if m.now() < getattr(m, 'spin_blocked_until', 0.):
                self.interrupt_scan()
                self.planner.end_scan(False, None, False)
                if self.guard_point is not None:
                    self.planner.reject(self.guard_point, m.now()-m.started)
                return False
            self.spin(angle, 'guard_spin')
        return True

    def spin(self, angle, kind):
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        # Allow enough time for smooth continuous 0.45 rad/s sweeps (up to 180 deg = ~7 s + margin).
        goal.time_allowance.sec = max(12, int(math.ceil(abs(angle) / .25)) + 6)
        self.owner.send(self.owner.spin, goal, kind)

    def completed(self, kind, status, reason):
        m = self.owner
        if kind == 'guard_spin':
            if reason in ('registered_marker','marker_hint','bump_contact'):
                self.interrupt_scan()
            else:
                self.sweep.turn_result(status == 4, m.now())
                if status != 4:
                    m.spin_blocked_until = max(getattr(m, 'spin_blocked_until', 0.), m.now()+15.)
                    if self.guard_point is not None:
                        self.watch.abort(self.guard_point)
        elif kind == 'guard_escape_turn':
            if status == 4:
                self.phase = 'drive'
            elif not self._tried_backup:
                self.phase = 'backup'
            else:
                self.phase = None
                self.attempt = m.now()
        elif kind == 'guard_backup':
            if status == 4:
                self.phase = None
                self.attempt = m.now()
                self.watch.failures.clear()
                self.watch.reset_progress(m.now())
            elif not self._tried_escape:
                self.phase = 'escape_turn_only'
            else:
                self.phase = None
                self.attempt = m.now()
        elif kind == 'guard_escape':
            self.phase = None
            self.attempt = m.now()
            if status == 4:
                self.watch.failures.clear()
                self.watch.reset_progress(m.now())
        m.scan_after = False

    def note_no_plan(self, pose_odom):
        """Escalate quickly when robot is pinched (0 reachable goals, e.g. right after marker approach)."""
        self.watch.abort(tuple(pose_odom))
        if self.startup and self.watch.due(self.owner.now()):
            self.startup = False
        if self.phase == 'retry':
            self.phase = 'escape'

    def _try_backup_escape(self):
        m = self.owner
        if self._tried_backup:
            return False
        if not (self.rear_clear(.42) and getattr(m, 'rear_clear', False) and m.backup.server_is_ready()):
            self._tried_backup = True
            return False
        self._tried_backup = True
        goal = BackUp.Goal()
        goal.target.x, goal.speed = 0.22, 0.08
        goal.time_allowance.sec = 6
        m.get_logger().warning('Guard recovery executing scan-checked 0.22 m BackUp from leg/obstacle')
        m.send(m.backup, goal, 'guard_backup')
        return True

    def recover(self):
        m = self.owner
        now = m.now()
        if self.phase is None:
            if not self.watch.due(now) or now-self.attempt < 10.:
                return False
            if not all(client.service_is_ready() for client in self.clear):
                return False
            self.attempt = now
            self._tried_backup = False
            self._tried_escape = False
            self.interrupt_scan()
            self.requests = [client.call_async(ClearEntireCostmap.Request()) for client in self.clear]
            self.phase = 'clearing'
            m.get_logger().warning('Guard recovery clearing local/global costmaps before replanning')
        if self.phase == 'clearing':
            m.zero()
            if all(request.done() for request in self.requests) or now-self.attempt > 2.5:
                self.phase, self.retry_until = 'retry', now+4.
            return True
        if self.phase == 'retry':
            if now < self.retry_until:
                return False
            self.phase = 'escape'
        if self.phase == 'backup':
            self.phase = None
            ok = self._try_backup_escape()
            if not ok:
                self.attempt = now
            return ok
        if self.phase in ('escape', 'escape_turn_only'):
            allow_backup = self.phase == 'escape'
            self.phase = None
            if self.laser is None:
                return False
            scan, yaw, stamp = self.laser
            if not 0. <= m.clock_seconds()-stamp <= .75:
                return False
            # When nose-blocked by a thin leg/obstacle (< 0.45 m ahead), backing up 0.22 m
            # clears the local_costmap inflation halo cleanly without failing in-place Spin.
            if allow_backup and not self.front_clear(.45) and self._try_backup_escape():
                return True
            if self._tried_escape or not self.drive.server_is_ready():
                self.attempt = now
                return False
            self._tried_escape = True
            angle = open_heading(scan, yaw, .75)
            self._escape_dist = .45
            if angle is None:
                # In dense chair-leg environments, fall back to a shorter 0.48 m clear window.
                angle = open_heading(scan, yaw, .48)
                self._escape_dist = .28
            if angle is None:
                return self._try_backup_escape() if allow_backup else False
            if abs(angle) > .08:
                self.spin(angle, 'guard_escape_turn')
                return True
            self.phase = 'drive'
        if self.phase == 'drive':
            self.phase = None
            dist = getattr(self, '_escape_dist', .45)
            need_clear = .75 if dist >= .40 else .48
            if not self.front_clear(need_clear):
                return False
            goal = DriveOnHeading.Goal()
            goal.target.x, goal.speed = float(dist), .15
            goal.time_allowance.sec = 7
            m.get_logger().warning(f'Guard recovery executing a scan-checked {dist:.2f} m departure')
            m.send(self.drive, goal, 'guard_escape')
            return True
        return False

    def pose_odom(self, pose, transform):
        return odom_xy(pose, transform)
