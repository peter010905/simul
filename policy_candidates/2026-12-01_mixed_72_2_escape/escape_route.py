"""Choose short recovery goals from onboard scan, global and local costmaps."""
import math

import numpy as np

from osp_mission.adaptive_faces import indices
from osp_mission.r32_drive import grid_from_message


def route_cost(grid, pose, bearing, distances):
    yaw = pose[2] + bearing
    points = pose[:2] + distances[:, None] * np.array([math.cos(yaw), math.sin(yaw)])
    row, col = indices(grid, points)
    if (row.min() < 0 or col.min() < 0 or row.max() >= grid.cells.shape[0] or
            col.max() >= grid.cells.shape[1]):
        return None
    costs = grid.cells[row, col]
    if costs[-1] != 0 or np.any((costs < 0) | (costs >= 99)):
        return None
    return float(costs.mean())


class EscapeRoutes:
    def __init__(self):
        self.anchor = None
        self.attempts = []

    def select(self, global_grid, local_grid, map_pose, local_pose, odom_pose,
               scan, laser_pose, step, minimum_range, half_width):
        # History follows odom, so map corrections and rolling costmap origins do not revive a failed goal.
        if self.anchor is None or np.linalg.norm(odom_pose[:2] - self.anchor) >= .30:
            self.anchor = odom_pose[:2].copy()
            self.attempts.clear()
        ranges = np.asarray(scan.ranges, dtype=float)
        if not len(ranges) or not math.isfinite(scan.angle_increment) or not scan.angle_increment:
            return None
        positive_inf = np.isposinf(ranges)
        ranges = np.where(positive_inf, scan.range_max, ranges)
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + laser_pose[2]
        ds = np.linspace(0., step, math.ceil(step / (.5 * min(global_grid.resolution, local_grid.resolution))) + 1)
        options = []
        for bearing in np.deg2rad(np.arange(-180, 180, 10)):
            ray = np.array([math.cos(bearing), math.sin(bearing)])
            from_laser = step * ray - laser_pose[:2]
            center = math.atan2(from_laser[1], from_laser[0])
            angle_delta = (angles - center + math.pi) % math.tau - math.pi
            sector = np.abs(angle_delta) <= half_width
            if (sector.sum() < max(1, math.floor(2 * half_width / abs(scan.angle_increment)) - 1)
                    or not valid[sector].all()
                    or np.min(ranges[sector]) < np.linalg.norm(from_laser) + minimum_range - step):
                continue
            global_cost = route_cost(global_grid, map_pose, bearing, ds)
            local_cost = route_cost(local_grid, local_pose, bearing, ds)
            if global_cost is None or local_cost is None:
                continue
            yaw = bearing + odom_pose[2]
            endpoint = odom_pose[:2] + step * np.array([math.cos(yaw), math.sin(yaw)])
            cost = max(global_cost, local_cost)
            # Retry only after moving or a marked reduction in this corridor's observed cost.
            if any(np.linalg.norm(endpoint - tried) < .24 and cost > previous_cost - 12.
                   for tried, previous_cost in self.attempts):
                continue
            options.append((cost, abs(bearing), bearing, endpoint))
        if not options:
            return None
        cost, _, bearing, endpoint = min(options, key=lambda item: item[:3])
        heading = map_pose[2] + bearing
        point = map_pose[:2] + step * np.array([math.cos(heading), math.sin(heading)])
        return point, heading, endpoint, cost


def pose_of(transform):
    t = transform.transform
    q = t.rotation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    return np.array([t.translation.x, t.translation.y, yaw])


def from_observations(owner, step, need, half_width):
    from rclpy.time import Time
    from tf2_ros import TransformException

    global_msg = owner.hybrid.drive.costmap
    local_msg = owner.hybrid.local_cost
    scan = getattr(owner, 'latest_scan', None)
    if any(m is None for m in (global_msg, local_msg, scan)):
        return None
    now = owner.clock_seconds()
    stamps = [Time.from_msg(m.header.stamp) for m in (global_msg, local_msg, scan)]
    if any(not -.1 <= now - stamp.nanoseconds / 1e9 <= limit
           for stamp, limit in zip(stamps, (3., 3., 1.))):
        return None
    base = owner.p('base_frame')
    if global_msg.header.frame_id != owner.p('map_frame'):
        return None
    try:
        map_pose = pose_of(owner.tf.lookup_transform(global_msg.header.frame_id, base, stamps[2]))
        odom_pose = pose_of(owner.tf.lookup_transform(owner.p('odom_frame'), base, stamps[2]))
        local_pose = (odom_pose if local_msg.header.frame_id == owner.p('odom_frame') else
                      pose_of(owner.tf.lookup_transform(local_msg.header.frame_id, base, stamps[2])))
        laser = pose_of(owner.tf.lookup_transform(base, scan.header.frame_id, stamps[2]))
    except TransformException:
        return None
    return owner.escape_routes.select(grid_from_message(global_msg), grid_from_message(local_msg),
                                     map_pose, local_pose, odom_pose, scan, laser, step, need, half_width)
