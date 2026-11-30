"""Read only the controller states already published by the running mission."""
import json
import time
import sys
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from pathlib import Path
def stamp(msg):
    return msg.sec+msg.nanosec*1e-9
rclpy.init()
node=rclpy.create_node('drive_clock_trace')
t={'clock':0.,'wheel':None}
node.create_subscription(Clock,'/clock',lambda m:t.update(clock=stamp(m.clock)),qos_profile_sensor_data)
node.create_subscription(Odometry,'/wheel/odom',lambda m:t.update(wheel=stamp(m.header.stamp)),qos_profile_sensor_data)
def report(msg):
    m=json.loads(msg.data)
    print(json.dumps(dict(wall=time.time(),sim=t['clock'],wheel=t['wheel'],reason=m.get('readiness_reason'),controllers=m.get('drive_controllers'),interrupted=m.get('sensor_interruptions'))),flush=True)
node.create_subscription(String,'/mission/status',report,10)
end=time.monotonic()+1500
while time.monotonic()<end and not Path(sys.argv[1]).exists():
    rclpy.spin_once(node,timeout_sec=.5)
node.destroy_node()
rclpy.shutdown()
