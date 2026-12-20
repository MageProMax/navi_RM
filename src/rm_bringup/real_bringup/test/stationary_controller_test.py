#!/usr/bin/env python3
"""Hold a synthetic chassis still for 12 seconds, then release it to the goal.

Only an isolated ROS domain is allowed. No CAN or other actuator is launched.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def main():
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 100, 'Require isolated domain'
    config = yaml.safe_load((Path(__file__).resolve().parents[1] /
                             'config/real_nav2_params_3d.yaml').read_text())
    params = {key: config[key] for key in
              ('planner_server', 'global_costmap', 'controller_server', 'local_costmap')}
    params['controller_server']['ros__parameters']['odom_topic']='/test_odom'
    folder = Path(tempfile.mkdtemp(prefix='stationary_controller_test_'))
    parameter_file = folder / 'params.yaml'
    parameter_file.write_text(yaml.safe_dump(params))
    log = (folder / 'planner.log').open('w')
    executable = Path(get_package_prefix('nav2_planner')) / 'lib/nav2_planner/planner_server'
    process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(parameter_file)],
                               stdout=log, stderr=subprocess.STDOUT)
    controller_log = (folder / 'controller.log').open('w')
    controller_executable = Path(get_package_prefix('nav2_controller')) / 'lib/nav2_controller/controller_server'
    controller = subprocess.Popen([str(controller_executable), '--ros-args', '--params-file', str(parameter_file)],
                                  stdout=controller_log, stderr=subprocess.STDOUT)
    rclpy.init()
    node = Node('stationary_controller_test')
    try:
        map_pub = node.create_publisher(OccupancyGrid, '/map', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        from sensor_msgs.msg import PointCloud2
        cloud_pub = node.create_publisher(PointCloud2, '/clearing_cloud', qos_profile_sensor_data)
        health = [False, -math.inf]
        def health_cb(msg):
            health[:] = [msg.data, time.monotonic()]
        health_sub = node.create_subscription(Bool, '/global_costmap/observation_current', health_cb, 1)
        costmaps = []
        costmap_sub = node.create_subscription(Costmap, '/global_costmap/costmap_raw',
                                              lambda msg: costmaps.append(msg), 1)
        local_costmaps = []
        local_costmap_sub = node.create_subscription(Costmap, '/local_costmap/costmap_raw',
                                                    lambda msg: local_costmaps.append(msg), 1)
        static_tf = StaticTransformBroadcaster(node)
        transforms = []
        for parent, child in [('map', 'odom'),
                              ('base_link', 'mid360'), ('base_link', 'nav_base_link')]:
            transform = TransformStamped()
            transform.header = Header(stamp=node.get_clock().now().to_msg(), frame_id=parent)
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.
            transforms.append(transform)
        static_tf.sendTransform(transforms)
        moving_tf = TransformBroadcaster(node)
        robot_x = [0.]
        odom_pub = node.create_publisher(Odometry, '/test_odom', 10)
        commands = []
        cmd_sub = node.create_subscription(Twist, '/cmd_vel',
            lambda m: commands.append((time.monotonic(), m)), 10)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 160
        grid.info.resolution = .05
        grid.info.origin.position.x = grid.info.origin.position.y = -4.
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * (160 * 160)
        map_pub.publish(grid)
        clearing = [True]
        mark_scan = [True]
        def publish_sensors():
            stamp = node.get_clock().now().to_msg()
            transform = TransformStamped()
            transform.header = Header(stamp=stamp, frame_id='odom')
            transform.child_frame_id='base_link'
            transform.transform.translation.x=robot_x[0]
            transform.transform.rotation.w=1.
            moving_tf.sendTransform(transform)
            odom=Odometry()
            odom.header=transform.header
            odom.child_frame_id='base_link'
            odom.pose.pose.position.x=robot_x[0]
            odom.pose.pose.orientation.w=1.
            odom_pub.publish(odom)
            scan = LaserScan()
            scan.header = Header(stamp=stamp, frame_id='base_link')
            scan.angle_min = -math.pi
            scan.angle_increment = math.pi / 180
            scan.angle_max = scan.angle_min + 359 * scan.angle_increment
            scan.range_min = .1
            scan.range_max = 10.
            # One half has no returns, matching the real sensor blind side.
            scan.ranges = [3. if mark_scan[0] and i>=180 else math.nan for i in range(360)]
            scan_pub.publish(scan)
            if clearing[0]:
                cloud_pub.publish(point_cloud2.create_cloud_xyz32(scan.header, [
                    (2.8 * math.cos(i * math.pi / 180), 2.8 * math.sin(i * math.pi / 180), .2)
                    for i in range(180)]))
        timer = node.create_timer(.08, publish_sensors)
        def until(predicate, timeout, label):
            end = time.monotonic() + timeout
            while not predicate() and time.monotonic() < end:
                assert process.poll() is None and controller.poll() is None, 'Nav2 process exited'
                rclpy.spin_once(node, timeout_sec=.02)
            assert predicate(), label
        def spin_for(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)
        for server in ('planner_server', 'controller_server'):
            state = node.create_client(ChangeState, '/'+server+'/change_state')
            until(state.service_is_ready, 8., server+' lifecycle service missing')
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                request = ChangeState.Request()
                request.transition.id = transition
                future = state.call_async(request)
                until(future.done, 8., server+' lifecycle transition timed out')
                assert future.result().success, server+' lifecycle transition failed'
        until(lambda: health[0], 5., 'Actual costmap never received observations')
        action = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        until(action.server_is_ready, 5., 'Planner action unavailable')
        def request_path(start=(0., 0.), target=(1., 0.)):
            goal = ComputePathToPose.Goal()
            goal.start.header.frame_id = goal.goal.header.frame_id = 'map'
            goal.start.pose.orientation.w = goal.goal.pose.orientation.w = 1.
            goal.start.pose.position.x, goal.start.pose.position.y = start
            goal.goal.pose.position.x, goal.goal.pose.position.y = target
            goal.use_start = True
            goal.planner_id = 'GridBased'
            future = action.send_goal_async(goal)
            until(future.done, 3., 'Path request not accepted')
            assert future.result().accepted
            return future.result().get_result_async()
        def check_path(future):
            until(future.done, 5., 'Planner remained blocked after observation recovery')
            result = future.result()
            assert result.status == GoalStatus.STATUS_SUCCEEDED, result.status
            assert len(result.result.path.poses) > 2, 'Planner returned empty path'
            return result.result.path
        path = check_path(request_path())
        follow = ActionClient(node, FollowPath, '/follow_path')
        until(follow.server_is_ready, 5., 'Controller action unavailable')
        request = FollowPath.Goal()
        request.path=path
        request.controller_id='FollowPath'
        request.goal_checker_id='general_goal_checker'
        sent=follow.send_goal_async(request)
        until(sent.done, 3., 'Controller did not accept path')
        assert sent.result().accepted
        result=sent.result().get_result_async()
        started=time.monotonic()
        spin_for(12.)
        assert not result.done(), 'Controller aborted or reported arrival while externally restrained'
        recent=[m for t,m in commands if t>started+10.]
        assert recent and any(math.hypot(m.linear.x,m.linear.y)>.03 for m in recent), 'Controller stopped trying after 10 seconds'
        print('PASS real MPPI remains active and commands translation after 12 seconds without movement')
        robot_x[0]=1.
        until(result.done, 3., 'Controller did not complete after the chassis reached its goal')
        assert result.result().status==GoalStatus.STATUS_SUCCEEDED, result.result().status
        print('PASS release to goal completes the original action without restart')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for child in (process, controller):
            child.send_signal(signal.SIGINT)
        for child in (process, controller):
            try:
                child.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=3.)
        log.close()
        controller_log.close()
        print('Planner log:', folder / 'planner.log')


if __name__ == '__main__':
    main()
