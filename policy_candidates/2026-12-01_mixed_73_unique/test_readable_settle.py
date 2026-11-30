from types import SimpleNamespace as NS
from unittest.mock import Mock

from osp_mission.dwell_peek import ReadableSettle


def test_delayed_or_blurred_exposures_never_shorten_the_hold():
    window=ReadableSettle(4,(20.516,230))
    assert window.matches(4,(20.516,230))
    assert not window.observe(19.,(0.,0.))
    assert not window.observe(20.7,(0.,0.))
    assert not window.observe(20.7,(0.,0.))
    assert not window.observe(20.8,(0.,.21))
    assert not window.observe(20.9,(0.,0.))
    assert not window.observe(21.,(0.,0.))
    assert window.observe(21.1,(0.,0.))
    assert not window.observe(21.2,(0.,0.))


def test_new_or_completed_action_supersedes_a_camera_wakeup():
    from osp_mission.mission import Mission
    settle=(20.516,230)
    for generation,active,expected in [(3,settle,True),(4,settle,False),(3,None,False)]:
        ticket=ReadableSettle(3,settle)
        for stamp in [20.7,20.9,21.1]:
            ticket.observe(stamp,(0.,0.))
        owner=NS(readable_settle=ticket,state='running',goal_handle=None,pending=False,
                 action_generation=generation,navigation_flow=NS(settle=active),tick=Mock(),get_logger=Mock())
        Mission.on_readable_settled(owner)
        Mission.on_readable_settled(owner)
        assert owner.tick.call_count==int(expected)


def test_processed_camera_frames_wake_the_ros_executor_once():
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo
    from osp_mission.mission import Mission

    context=Context()
    context.init()
    node=Node('test_readable_settle_executor',context=context)
    executor=SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        now=node.get_clock().now().nanoseconds*1e-9
        settle=(now-.66,10)
        owner=NS(state='running', goal_handle=None, pending=False, action_generation=7,
                 navigation_flow=NS(settle=settle), readable_settle=ReadableSettle(7,settle),
                 tick=Mock(), get_logger=node.get_logger, get_clock=node.get_clock,
                 camera_diagnostics={'received':0,'accepted':10},camera_stamp=None,
                 motion=NS(at=lambda stamp:(0.,0.)),rate=NS(observe=lambda stamp:None),
                 dwell=NS(goal={},phase='idle',frame=lambda *args:None),observe_camera=lambda:None)
        owner.readable_wakeup=node.create_guard_condition(lambda:Mission.on_readable_settled(owner))
        for offset in (-.35,-.25,-.12,-.08):
            m=CameraInfo();m.width=m.height=250
            m.k=[173.,0.,125.,0.,173.,125.,0.,0.,1.]
            m.header.stamp=Time(nanoseconds=round((now+offset)*1e9)).to_msg()
            Mission.on_camera(owner,m)
        for _ in range(5):
            executor.spin_once(timeout_sec=.05)
        owner.tick.assert_called_once_with()
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
