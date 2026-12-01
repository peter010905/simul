"""Execute guard scans and bounded, collision-checked recovery with Nav2."""
import math

import numpy as np
from nav2_msgs.action import DriveOnHeading, Spin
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
        if (m.state == 'running' and getattr(m, 'kind', '') == 'guard_escape' and (m.pending or m.goal_handle)
                and not self.front_clear(.30)):
            m.cancel_action('guard_lidar_stop')
            m.zero()

    def front_clear(self, distance):
        if self.laser is None:
            return False
        scan, yaw, stamp = self.laser
        return (0. <= self.owner.clock_seconds()-stamp <= .75
                and clear_window(scan, yaw, 0., distance))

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
        if 'guard_mode' in goal:
            self.progress = (tuple(pose_odom), self.owner.now())

    def position(self, xy, now):
        m = self.owner
        busy = m.pending or m.goal_handle
        self.watch.observe(xy, now)
        if self.phase == 'retry' and self.watch.last_progress == now and not self.watch.failures:
            self.phase = None
        if not (self.progress and busy and m.kind == 'nav' and not m.cancel_reason):
            return
        anchor, since = self.progress
        if math.dist(xy, anchor) >= .20:
            self.progress = (xy, now)
        elif now-since >= 8.:
            goal = m.inspection_goal
            self.planner.reject(goal['guard_odom'], now-m.started)
            m.cancel_action('guard_no_progress')
            m.zero()
            self.progress = None

    def nav_result(self, status, reason, goal):
        m = self.owner
        if status == 4:
            self.watch.failures.clear()
            if self.phase == 'retry':
                self.phase = None
        if status == 6 and self.failed_plan and goal and reason not in ('nav2_unavailable', 'bump_contact'):
            xy = goal.get('guard_odom') or (goal['x'], goal['y'])
            self.watch.abort(xy)
            if self.phase == 'retry':
                self.phase = 'escape'
        if goal and 'guard_mode' in goal:
            self.progress = None
            if status == 4:
                narrow = goal['guard_sector'] <= math.pi/2 and goal['guard_mode'] == 'shadow'
                self.begin_scan(goal['guard_odom'], narrow, goal['guard_sector'])
            elif status == 6:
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
        return {i for i in ids if i in m.targets and math.dist(xy, m.targets[i]) <= 1.5}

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

    def begin_scan(self, point_odom, narrow=False, width=math.tau):
        m = self.owner
        hfov = getattr(m, 'inspection_camera', (0., math.radians(65)))[1]
        self.guard_point = point_odom
        self.sweep.begin(m.now(), m.rate.fps, narrow, width, hfov)
        self.planner.begin_scan()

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
            self.begin_scan(pose_odom)
        if not self.sweep.active:
            return False
        m.zero()
        action, angle = self.sweep.step(m.now())
        self.stop_signal.publish(Bool(data=action == 'hold'))
        if action == 'finish':
            self.watch.reset_progress(m.now())
            self.planner.end_scan(True, self.guard_point, True)
            m.get_logger().info(f'Guard scan finished at {self.guard_point}: {len(self.planner.seen)} surface bins seen')
        elif action == 'failed':
            self.interrupt_scan()
            self.planner.end_scan(False, None, False)
            self.planner.reject(self.guard_point, m.now()-m.started)
        elif action == 'rotate':
            self.spin(angle, 'guard_spin')
        return True

    def spin(self, angle, kind):
        goal = Spin.Goal()
        goal.target_yaw = angle
        goal.time_allowance.sec = 11
        self.owner.send(self.owner.spin, goal, kind)

    def completed(self, kind, status, reason):
        m = self.owner
        if kind == 'guard_spin':
            if reason in ('registered_marker','marker_hint','bump_contact'):
                self.interrupt_scan()
            else:
                self.sweep.turn_result(status == 4, m.now())
        elif kind == 'guard_escape_turn':
            self.phase = 'drive' if status == 4 else None
        elif kind == 'guard_escape':
            self.phase = None
            if status == 4:
                self.watch.failures.clear()
                self.watch.reset_progress(m.now())
        m.scan_after = False

    def recover(self):
        m = self.owner
        now = m.now()
        if self.phase is None:
            if not self.watch.due(now) or now-self.attempt < 22.:
                return False
            if not all(client.service_is_ready() for client in self.clear):
                return False
            self.attempt = now
            self.interrupt_scan()
            self.requests = [client.call_async(ClearEntireCostmap.Request()) for client in self.clear]
            self.phase = 'clearing'
            m.get_logger().warning('Guard recovery clearing local/global costmaps before replanning')
        if self.phase == 'clearing':
            m.zero()
            if all(request.done() for request in self.requests) or now-self.attempt > 3.:
                self.phase, self.retry_until = 'retry', now+8.
            return True
        if self.phase == 'retry':
            if now < self.retry_until:
                return False
            self.phase = 'escape'
        if self.phase == 'escape':
            self.phase = None
            if self.laser is None or not self.drive.server_is_ready():
                return False
            scan, yaw, stamp = self.laser
            if not 0. <= m.clock_seconds()-stamp <= .75:
                return False
            angle = open_heading(scan, yaw)
            if angle is None:
                return False
            if abs(angle) > .08:
                self.spin(angle, 'guard_escape_turn')
                return True
            self.phase = 'drive'
        if self.phase == 'drive':
            self.phase = None
            if not self.front_clear(.75):
                return False
            goal = DriveOnHeading.Goal()
            goal.target.x, goal.speed = .45, .15
            goal.time_allowance.sec = 7
            m.get_logger().warning('Guard recovery executing a scan-checked 0.45 m departure')
            m.send(self.drive, goal, 'guard_escape')
            return True
        return False

    def pose_odom(self, pose, transform):
        return odom_xy(pose, transform)
