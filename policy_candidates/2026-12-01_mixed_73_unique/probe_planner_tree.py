"""Exercise the installed Nav2 navigator with stub action endpoints on a dedicated test domain."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from bt_evidence import planner_retries, tree_records
from rclpy.action import ActionClient, ActionServer
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import rclpy


def probe(tree):
    if os.environ.get('ROS_DOMAIN_ID')!='172' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Use the isolated test domain 172 with localhost discovery')
    rclpy.init()
    node=Node('probe_planner_actions')
    transitions=[]
    node.create_subscription(BehaviorTreeLog,'/behavior_tree_log',
                             lambda msg:transitions.extend(tree_records(msg)),50)
    calls=[]
    response={}
    def compute(goal):
        planner=goal.request.planner_id
        calls.append(planner)
        result=ComputePathToPose.Result()
        result.error_code=response[planner]
        if result.error_code:
            goal.abort()
        else:
            result.path.header=goal.request.goal.header
            result.path.poses=[goal.request.goal]
            goal.succeed()
        return result
    def follow(goal):
        calls.append('FollowPath')
        goal.succeed()
        return FollowPath.Result()
    endpoints=[ActionServer(node,ComputePathToPose,'compute_path_to_pose',compute),
               ActionServer(node,FollowPath,'follow_path',follow)]
    tf=StaticTransformBroadcaster(node)
    frame=TransformStamped()
    frame.header.stamp=node.get_clock().now().to_msg()
    frame.header.frame_id='map';frame.child_frame_id='base_link'
    frame.transform.rotation.w=1.
    tf.sendTransform(frame)
    def awaited(future,timeout=20.):
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('Timed out waiting for navigator probe')
        return future.result()
    exe=Path(get_package_prefix('nav2_bt_navigator'))/'lib/nav2_bt_navigator/bt_navigator'
    reports=[]
    with tempfile.TemporaryFile(mode='w+') as log:
        child=subprocess.Popen([str(exe),'--ros-args','-p','navigators:=[navigate_to_pose]',
                                '-p','navigate_to_pose.plugin:=nav2_bt_navigator::NavigateToPoseNavigator',
                                '-p',f'default_nav_to_pose_bt_xml:={tree.resolve()}','-p','robot_base_frame:=base_link'],
                               stdout=log,stderr=subprocess.STDOUT)
        try:
            life=node.create_client(ChangeState,'/bt_navigator/change_state')
            if not life.wait_for_service(timeout_sec=15):
                raise TimeoutError('Nav2 lifecycle service unavailable')
            for transition in (1,3):
                req=ChangeState.Request();req.transition.id=transition
                if not awaited(life.call_async(req)).success:
                    raise RuntimeError('Navigator failed lifecycle transition')
            client=ActionClient(node,NavigateToPose,'navigate_to_pose')
            if not client.wait_for_server(timeout_sec=10.):
                raise TimeoutError('Navigator action did not activate')
            no_path=ComputePathToPose.Result.NO_VALID_PATH
            tf_error=ComputePathToPose.Result.TF_ERROR
            for nav,smac,status,expected in [
                (0,0,GoalStatus.STATUS_SUCCEEDED,['GridBased','FollowPath']),
                (no_path,0,GoalStatus.STATUS_SUCCEEDED,['GridBased','RecoveryGrid','FollowPath']),
                (no_path,no_path,GoalStatus.STATUS_ABORTED,['GridBased','RecoveryGrid']),
                (tf_error,0,GoalStatus.STATUS_ABORTED,['GridBased']),
            ]:
                calls.clear(); response.update(GridBased=nav,RecoveryGrid=smac)
                goal=NavigateToPose.Goal();goal.pose=PoseStamped()
                goal.pose.header.frame_id='map';goal.pose.header.stamp=node.get_clock().now().to_msg()
                goal.pose.pose.position.x=1.;goal.pose.pose.orientation.w=1.
                handle=awaited(client.send_goal_async(goal));assert handle.accepted
                actual=awaited(handle.get_result_async()).status
                if actual!=status or calls!=expected:
                    raise AssertionError((nav,smac,actual,list(calls),expected))
                reports.append(dict(NavFn_error=nav,Smac_error=smac,status=actual,calls=list(calls)))
            until=time.monotonic()+1.
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.05)
            observed=[r['secondary_result'] for r in planner_retries(transitions)]
            if observed!=['SUCCESS','FAILURE']:
                raise AssertionError(('Native fallback transition mismatch',observed,transitions))
        except Exception:
            log.seek(0);print(log.read()[-3500:],flush=True)
            raise
        finally:
            child.send_signal(signal.SIGINT)
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill();child.wait()
            for endpoint in endpoints:endpoint.destroy()
            node.destroy_node();rclpy.shutdown()
    return reports


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('tree',type=Path)
    print(json.dumps(probe(p.parse_args().tree),indent=2))
