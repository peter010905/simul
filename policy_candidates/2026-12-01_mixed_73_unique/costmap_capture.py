"""Passive, timestamped Nav2 grids near recorded policy decisions; evaluator process only."""
from collections import deque
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.msg import BehaviorTreeLog
from sensor_msgs.msg import LaserScan
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from bt_evidence import tree_records
from metric_trace import subscribe as record_metric_hints
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def stamp(msg):
    return msg.header.stamp.sec + 1e-9*msg.header.stamp.nanosec


def preceding(history, target):
    return max((m for m in history if 0<=target-stamp(m)<=3),key=stamp,default=None)


def capture(root):
    rclpy.init()
    node=Node('passive_policy_costmap_recorder')
    names=('global','local')
    history={name:deque(maxlen=24) for name in names}
    def receiver(queue):
        def record(msg):
            queue.append(msg)
        return record

    scans=deque(maxlen=100)
    node.create_subscription(LaserScan,'/scan',receiver(scans),qos_profile_sensor_data)
    transforms=Buffer()
    listener=TransformListener(transforms,node)
    for name in names:
        node.create_subscription(OccupancyGrid,f'/{name}_costmap/costmap',receiver(history[name]),qos_profile_sensor_data)
    out=root.parent.parent/'costmap_evidence'/root.name
    out.mkdir(parents=True,exist_ok=True)
    metric_stream=record_metric_hints(node,out)
    events_path=out/'bt-events.jsonl'
    def tree_events(message):
        records=tree_records(message)
        if records:
            with events_path.open('a') as stream:
                for record in records:
                    stream.write(json.dumps(record,separators=(',',':'))+'\n')
    node.create_subscription(BehaviorTreeLog,'/behavior_tree_log',tree_events,50)
    handled=set()
    zero=None
    poll=0.
    try:
        while rclpy.ok() and not any((root/f).exists() for f in ('metrics.json','failure.json')):
            rclpy.spin_once(node,timeout_sec=.25)
            if time.monotonic()<poll:
                continue
            poll=time.monotonic()+1.
            if zero is None:
                events=root/'events.jsonl'
                if not events.exists():
                    continue
                for line in events.read_text().splitlines():
                    try:
                        e=json.loads(line)
                    except ValueError:
                        continue
                    if e.get('event')=='start_ack':
                        zero=float(e['sim'])
                        break
                if zero is None:
                    continue
            for path in sorted((root/'native/policy_decisions').glob('*.npz')):
                if path.name in handled:
                    continue
                with np.load(path,allow_pickle=False) as decision:
                    elapsed=float(decision['elapsed'])
                target=zero+elapsed
                sample=dict(decision_elapsed_s=elapsed,observer_start_s=zero)
                for name in names:
                    msg=preceding(history[name],target)
                    if msg is not None:
                        info=msg.info
                        q=info.origin.orientation
                        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                        sample[name]=np.asarray(msg.data,np.int8).reshape(info.height,info.width)
                        sample[name+'_stamp']=stamp(msg)
                        sample[name+'_frame']=msg.header.frame_id
                        sample[name+'_origin']=(info.origin.position.x,info.origin.position.y,yaw)
                        sample[name+'_resolution']=info.resolution
                at_decision=Time(nanoseconds=round(target*1e9))
                try:
                    transform=transforms.lookup_transform('odom','map',at_decision).transform
                    q=transform.rotation
                    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    sample['map_to_odom']=(transform.translation.x,transform.translation.y,yaw)
                except TransformException:
                    pass
                scan=preceding(scans,target)
                if scan is not None and target-stamp(scan)<=1.:
                    sample.update(scan_ranges=np.asarray(scan.ranges,np.float32),scan_stamp=stamp(scan),
                                  scan_frame=scan.header.frame_id,scan_angle_min=scan.angle_min,
                                  scan_angle_increment=scan.angle_increment,scan_range_min=scan.range_min,
                                  scan_range_max=scan.range_max)
                    at=Time.from_msg(scan.header.stamp)
                    for key,dst,src in [('map_pose','map','base_link'),('odom_pose','odom','base_link'),
                                        ('laser_pose','base_link',scan.header.frame_id)]:
                        try:
                            frame=transforms.lookup_transform(dst,src,at).transform
                        except TransformException:
                            continue
                        q=frame.rotation
                        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                        sample[key]=(frame.translation.x,frame.translation.y,yaw)
                if len(sample)>2:
                    tmp=out/(path.stem+'.tmp')
                    with tmp.open('wb') as stream:
                        np.savez_compressed(stream,**sample)
                    tmp.replace(out/path.name)
                handled.add(path.name)
    finally:
        node.destroy_node()
        if metric_stream:
            metric_stream.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    capture(Path(sys.argv[1]))
