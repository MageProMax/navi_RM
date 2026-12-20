#!/usr/bin/env python3
"""Exercise the real client against an isolated fake Nav2 server, without CAN."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, UInt8MultiArray
from std_srvs.srv import Trigger
from rm_interfaces.msg import Goal, NavigationStatus
from ament_index_python.packages import get_package_prefix

assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 100, 'Require isolated ROS domain'
rclpy.init()
node = Node('navigation_health_probe')
accepted = []
def abort_goal(handle):
    handle.abort()
    return NavigateToPose.Result()
server = ActionServer(node, NavigateToPose, '/navigate_to_pose',
    execute_callback=abort_goal, handle_accepted_callback=accepted.append)
folder = Path(tempfile.mkdtemp(prefix='nav_client_health_'))
log = (folder / 'client.log').open('w')
binary = Path(os.environ.get('NAV_CLIENT_BINARY', str(Path(get_package_prefix('rm_bnrobot_function')) / 'lib/rm_bnrobot_function/nav_pose')))
process = subprocess.Popen([str(binary), '--ros-args', '-p', 'require_motion_ready:=true',
                            '-p', 'require_observation_health:=true', '-p', 'require_tracking_health:=true',
                            '-p', 'require_registration_health:=true', '-p', 'auto_retry_aborted_goals:=true'], stdout=log, stderr=subprocess.STDOUT)
try:
    states = []
    sub = node.create_subscription(NavigationStatus, '/navigation/client/status', states.append, 10)
    target = node.create_publisher(Goal, '/targetPose', 10)
    # The old intended-frame heartbeat must not satisfy the new transport gate.
    frames = node.create_publisher(UInt8MultiArray, '/can_twist/command_frame', 1)
    health = {name: False for name in ('local', 'global', 'transport', 'tracking', 'localization')}
    pubs = {name: node.create_publisher(Bool, topic, 1) for name, topic in [
        ('local', '/local_costmap/observation_current'),
        ('global', '/global_costmap/observation_current'),
        ('transport', '/can_twist/transport_ready'),
        ('tracking', '/fastlio2/tracking_ready'), ('localization', '/localizer/localization_ready')]}
    def publish_health():
        for name, pub in pubs.items():
            if health[name] is not None:
                pub.publish(Bool(data=health[name]))
        frames.publish(UInt8MultiArray(data=[0]*8))
    timer = node.create_timer(.05, publish_health)
    def wait(predicate, timeout=4.):
        end = time.monotonic()+timeout
        while not predicate() and time.monotonic()<end:
            assert process.poll() is None, 'Client exited: '+(folder/'client.log').read_text()
            rclpy.spin_once(node, timeout_sec=.02)
        assert predicate(), 'Condition timed out; latest state: '+str(states[-1] if states else None)
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.02)
    wait(lambda: target.get_subscription_count()>0 and bool(states))
    goal = Goal()
    goal.goal_frame_id='map'
    goal.goal_x=1.
    target.publish(goal)
    wait(lambda: states[-1].state=='waiting_motion')
    spin(.3)
    assert not accepted, 'Intended CAN frame was mistaken for successful transport'
    health['transport']=True
    health['local']=True
    wait(lambda: states[-1].state=='waiting_localization')
    assert not accepted, 'Goal dispatched without tracking/registration quality'
    health['tracking']=True
    spin(.2)
    assert not accepted, 'Goal dispatched without successful global registration'
    health['localization']=True
    wait(lambda: states[-1].state=='waiting_observations')
    assert not accepted, 'Goal dispatched with unhealthy global observations'
    health['global']=True
    wait(lambda: len(accepted)==1 and states[-1].state=='executing')
    print('PASS goal dispatch requires successful transport and both observation sources')
    for quality in ('tracking', 'localization'):
        health[quality]=False
        source = 'FAST-LIO' if quality=='tracking' else '全局地图配准'
        wait(lambda: states[-1].state=='waiting_localization' and source in states[-1].message)
        health[quality]=True
        wait(lambda: states[-1].state=='executing')
    health['tracking']=None
    wait(lambda: states[-1].state=='waiting_localization' and '状态过期' in states[-1].message)
    health['tracking']=True
    wait(lambda: states[-1].state=='executing')
    health['global']=False
    wait(lambda: states[-1].state=='waiting_observations')
    assert states[-1].distance_remaining<0, 'Fault was displayed as zero distance remaining'
    health['global']=True
    wait(lambda: states[-1].state=='executing')
    health['transport']=False
    wait(lambda: states[-1].state=='waiting_motion')
    health['transport']=True
    wait(lambda: states[-1].state=='executing')
    health['transport']=None
    wait(lambda: states[-1].state=='waiting_motion')
    assert len(accepted)==1, 'Fault status unexpectedly resent the active goal'
    print('PASS active-task fault reporting, heartbeat timeout and no false zero distance')
    health['transport']=True
    wait(lambda: states[-1].state=='executing')
    started=time.monotonic()
    accepted[0].execute()
    wait(lambda: len(accepted)==2 and states[-1].state=='executing')
    assert accepted[1].request.pose.pose.position.x==1., 'Retry lost the original target'
    assert time.monotonic()-started<1.5, 'Automatic retry took too long'
    print('PASS aborted task automatically retries the original goal without user input')
    # Interrupt health during a failure, then pause before health recovers.
    health['global']=False
    wait(lambda: states[-1].state=='waiting_observations')
    accepted[1].execute()
    spin(.3)
    assert len(accepted)==2, 'Retry ignored observation outage'
    def control(name):
        client=node.create_client(Trigger, '/navigation/client/'+name)
        wait(client.service_is_ready)
        future=client.call_async(Trigger.Request())
        wait(future.done)
        assert future.result().success, future.result().message
    control('pause')
    health['global']=True
    spin(.6)
    assert len(accepted)==2 and states[-1].state=='paused', 'Pause was undone by automatic retry'
    control('start')
    wait(lambda: len(accepted)==3 and states[-1].state=='executing')
    # A late failure for the old target must not reissue it after a new target.
    goal.goal_x=2.
    target.publish(goal)
    wait(lambda: len(accepted)==4)
    accepted[2].execute()
    spin(.5)
    assert len(accepted)==4 and accepted[-1].request.pose.pose.position.x==2.
    control('stop')
    accepted[3].execute()
    spin(.6)
    assert len(accepted)==4 and states[-1].state=='stopped', 'Stop was undone by automatic retry'
    print('PASS outage holds retry; explicit pause/stop and new targets take precedence')
finally:
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=4.)
    except subprocess.TimeoutExpired:
        process.kill(); process.wait(timeout=2.)
    log.close()
    server.destroy()
    node.destroy_node()
    rclpy.shutdown()
    print('Client log:', folder/'client.log')
