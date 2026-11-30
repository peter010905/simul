"""Passive trace of the detector's image bearings and map-frame range observations."""
import fcntl
import json
from pathlib import Path
import sys
import time


def subscribe(node, output):
    from std_msgs.msg import String
    output.mkdir(parents=True, exist_ok=True)
    stream=(output/'metric-hints.jsonl').open('a', buffering=1)
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        stream.close()
        return None

    def append(record):
        record['received_unix']=time.time()
        stream.write(json.dumps(record,separators=(',',':'))+'\n')

    topics=('marker_candidates','marker_observations','marker_bearing')
    append(dict(event='subscriber_started',topics=topics))
    def callback(source):
        def receive(message):
            try:
                evidence=json.loads(message.data)
            except ValueError:
                return
            append(dict(source=source, evidence=evidence))
        return receive

    for topic in topics:
        node.create_subscription(String,'/mission/'+topic,callback(topic),10)
    return stream


def observe_remaining(root):
    import rclpy
    rclpy.init()
    node=rclpy.create_node('passive_metric_hint_recorder')
    stream=subscribe(node,root.parent.parent/'costmap_evidence'/root.name)
    try:
        while stream and rclpy.ok() and not any((root/k).exists() for k in ('metrics.json','failure.json')):
            rclpy.spin_once(node,timeout_sec=.5)
    finally:
        node.destroy_node()
        if stream:
            stream.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    observe_remaining(Path(sys.argv[1]))
