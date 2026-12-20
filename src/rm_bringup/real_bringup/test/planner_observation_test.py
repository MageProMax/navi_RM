#!/usr/bin/env python3
"""Run the real Nav2 planner with synthetic observations on an isolated domain.

No CAN is launched and no FollowPath or NavigateToPose goal is sent.
The controller is activated only to check its real local costmap configuration.
"""
import math
import json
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
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def main():
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 100, 'Require isolated domain'
    config = yaml.safe_load((Path(__file__).resolve().parents[1] /
                             'config/real_nav2_params_3d.yaml').read_text())
    params = {key: config[key] for key in
              ('planner_server', 'global_costmap', 'controller_server', 'local_costmap')}
    dual = os.environ.get('TEST_DUAL') == '1'
    if dual:
        import runpy
        launch_file = Path(__file__).resolve().parents[1] / 'launch/navigation_3d_core.launch.py'
        runpy.run_path(str(launch_file))['NavigationParameters'].add_secondary(params)
    folder = Path(tempfile.mkdtemp(prefix='planner_observation_test_'))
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
    node = Node('planner_observation_test')
    try:
        map_pub = node.create_publisher(OccupancyGrid, '/map', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        from sensor_msgs.msg import PointCloud2
        cloud_pub = node.create_publisher(PointCloud2, '/clearing_cloud', qos_profile_sensor_data)
        secondary_live = [dual]
        if dual:
            second_scan = node.create_publisher(LaserScan, '/scan_secondary', qos_profile_sensor_data)
            second_cloud = node.create_publisher(PointCloud2, '/clearing_cloud_secondary', qos_profile_sensor_data)
        health = [False, -math.inf]
        def health_cb(msg):
            health[:] = [msg.data, time.monotonic()]
        health_sub = node.create_subscription(Bool, '/global_costmap/observation_current', health_cb, 1)
        diagnostics = {}
        diagnostic_sub = node.create_subscription(String, '/global_costmap/observation_diagnostics',
            lambda msg: diagnostics.update(json.loads(msg.data)), 1)
        costmaps = []
        costmap_sub = node.create_subscription(Costmap, '/global_costmap/costmap_raw',
                                              lambda msg: costmaps.append(msg), 1)
        local_costmaps = []
        local_costmap_sub = node.create_subscription(Costmap, '/local_costmap/costmap_raw',
                                                    lambda msg: local_costmaps.append(msg), 1)
        static_tf = StaticTransformBroadcaster(node)
        transforms = []
        for parent, child in [('odom', 'base_link'),
                              ('base_link', 'mid360_secondary'), ('base_link', 'mid360'), ('base_link', 'nav_base_link')]:
            transform = TransformStamped()
            transform.header = Header(stamp=node.get_clock().now().to_msg(), frame_id=parent)
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.
            transforms.append(transform)
        static_tf.sendTransform(transforms)
        dynamic_tf = TransformBroadcaster(node)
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
        empty_cloud = [False]
        cloud_frame = ['base_link']
        def publish_sensors():
            stamp = node.get_clock().now().to_msg()
            # Real localization and cloud messages arrive asynchronously.
            # Keep map TF 120 ms behind incoming observations to exercise retry.
            from rclpy.duration import Duration
            transform = TransformStamped()
            transform.header = Header(stamp=(node.get_clock().now()-Duration(seconds=.12)).to_msg(),frame_id='map')
            transform.child_frame_id = 'odom'
            transform.transform.rotation.z = math.sin(.1)
            transform.transform.rotation.w = math.cos(.1)
            dynamic_tf.sendTransform(transform)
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
            if secondary_live[0]:
                second_scan.publish(scan)
                second_cloud.publish(point_cloud2.create_cloud_xyz32(scan.header, []))
            if clearing[0]:
                header = Header(stamp=stamp,frame_id=cloud_frame[0])
                cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, [] if empty_cloud[0] else [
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
        check_path(request_path())
        if dual:
            until(lambda: len(diagnostics.get('sources', [])) == 4, 3., 'Missing dual sources')
            secondary_live[0] = False
            until(lambda: not health[0], 3., 'Secondary outage ignored')
            secondary_live[0] = True
            until(lambda: health[0], 3., 'Secondary did not recover')
            check_path(request_path())
        # Empty clearing clouds are valid measurements with no supported rays.
        # They must refresh health without inventing any free-space clearing.
        empty_cloud[0] = True
        mark_scan[0] = False
        accepted_before = {d['source']:d['accepted'] for d in diagnostics['sources']}
        spin_for(2.)
        until(lambda: health[0], 3., 'Empty clearing clouds incorrectly declared a source outage')
        for source in diagnostics['sources']:
            assert source['accepted'] > accepted_before[source['source']], source
        assert any(d['tf_wait']>0 for d in diagnostics['sources']), 'Delayed TF was not exercised'
        check_path(request_path())
        print('PASS delayed dynamic map TF and empty clearing-cloud stream remain usable')
        cloud_frame[0] = 'missing_cloud_frame'
        until(lambda: not health[0], 3., 'Missing cloud TF was ignored')
        until(lambda: any(d['source']=='clearing_cloud' and d['tf_wait']>0 for d in diagnostics['sources']),
              3., 'Missing TF diagnostic not reported')
        cloud_frame[0] = 'base_link'
        until(lambda: health[0], 3., 'Cloud source failed to recover after missing TF')
        check_path(request_path())
        empty_cloud[0] = False
        mark_scan[0] = True
        # Hold the clearing source while /scan and map publication stay healthy.
        clearing[0] = False
        until(lambda: not health[0], 3., 'Cloud outage not reported by actual costmap')
        waiting = request_path()
        spin_for(.5)
        assert not waiting.done(), 'Planner used a costmap with stale observations'
        clearing[0] = True
        check_path(waiting)
        until(lambda: health[0], 2., 'Health did not recover')
        # Repeat to detect subscriptions that work only before the first outage.
        clearing[0] = False
        until(lambda: not health[0], 3., 'Second outage was ignored')
        clearing[0] = True
        until(lambda: health[0], 3., 'Second recovery failed')
        check_path(request_path())
        print('PASS real PlannerServer: initial path, stale-source wait, recovery, repeated outage')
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
