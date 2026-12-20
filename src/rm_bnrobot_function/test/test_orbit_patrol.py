#!/usr/bin/env python3
"""Run orbit patrol through its actual ROS services on a fake Nav2 server."""
import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.srv import IsPathValid
from rclpy.action import ActionServer, CancelResponse
from rclpy.node import Node
from rm_interfaces.msg import Goal, NavigationStatus
from rm_interfaces.srv import ConfigureOrbit
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def main():
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 100, 'Require isolated ROS domain'
    rclpy.init()
    node = Node('orbit_patrol_test')
    poses, arcs, checks, statuses = [], [], [], []
    outcomes = {}
    blocked = False
    radius, center = 1.2, (3., -2.)
    bearing = 0.
    broadcaster = TransformBroadcaster(node)

    def publish_pose():
        pose = TransformStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.child_frame_id = 'nav_base_link'
        pose.transform.translation.x = center[0] + radius * math.cos(bearing)
        pose.transform.translation.y = center[1] + radius * math.sin(bearing)
        pose.transform.rotation.w = 1.
        broadcaster.sendTransform(pose)

    node.create_timer(.05, publish_pose)

    def complete(handle, action):
        getattr(handle, outcomes.pop(bytes(handle.goal_id.uuid)))()
        return action.Result()

    def make_server(action, name, received):
        return ActionServer(node, action, name,
                            execute_callback=lambda handle: complete(handle, action),
                            handle_accepted_callback=received.append,
                            cancel_callback=lambda _: CancelResponse.ACCEPT)

    pose_server = make_server(NavigateToPose, '/navigate_to_pose', poses)
    orbit_server = make_server(FollowPath, '/follow_path', arcs)

    def check_path(request, response):
        checks.append(request.path)
        response.is_valid = not blocked
        return response

    node.create_service(IsPathValid, '/is_path_valid', check_path)
    node.create_subscription(NavigationStatus, '/navigation/client/status', statuses.append, 10)
    emergency = node.create_publisher(Bool, '/emergency_stop', 10)
    service = node.create_client(ConfigureOrbit, '/navigation/client/configure_orbit')
    controls = {name: node.create_client(Trigger, '/navigation/client/'+name)
                for name in ('start', 'pause', 'stop')}
    log_path = Path(os.environ['ROS_LOG_DIR']) / 'orbit-client.log'
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open('w') as log:
        process = subprocess.Popen([os.environ['NAV_CLIENT_BINARY']], stdout=log,
                                   stderr=subprocess.STDOUT)
        try:
            def wait(predicate, timeout=4.):
                end = time.monotonic()+timeout
                while not predicate() and time.monotonic() < end:
                    assert process.poll() is None, log_path.read_text()
                    rclpy.spin_once(node, timeout_sec=.02)
                assert predicate(), statuses[-1] if statuses else log_path.read_text()

            def call(client, request, success=True):
                wait(client.service_is_ready)
                future = client.call_async(request)
                wait(future.done)
                assert future.result().success == success, future.result().message

            def control(name):
                call(controls[name], Trigger.Request())

            def finish(handle, outcome='succeed'):
                outcomes[bytes(handle.goal_id.uuid)] = outcome
                handle.execute()

            def xy(pose):
                return pose.pose.position.x, pose.pose.position.y

            def arc_points(handle):
                return [xy(p) for p in handle.request.path.poses]

            request = ConfigureOrbit.Request(frame_id='map', loop=False,
                                             point_names=['center', 'other'],
                                             points=[Goal(goal_x=x, goal_y=y)
                                                     for x, y in [center, (6., 4.)]])
            call(service, request, False)
            request.point_names = request.point_names[:1]
            request.points = request.points[:1]
            request.orbit_radius = .1
            call(service, request, False)
            request.orbit_radius = radius
            call(service, request)
            wait(lambda: statuses and statuses[-1].state == 'ready')
            assert not poses and not arcs, 'Applying the configuration started motion'
            assert statuses[-1].point_name == 'center'
            control('start')
            wait(lambda: len(poses) == 1)
            assert xy(poses[0].request.pose) == center
            finish(poses[0])
            wait(lambda: len(poses) == 2)
            assert xy(poses[1].request.pose) == (center[0]+radius, center[1])
            blocked = True
            finish(poses[1])
            wait(lambda: statuses[-1].state == 'orbit_blocked')
            assert not arcs and len(checks) == 1

            blocked = False
            control('start')
            wait(lambda: len(arcs) == 1)
            first = arc_points(arcs[0])
            assert first[0] == (center[0]+radius, center[1])
            assert arcs[0].request.path.header.frame_id == 'map'
            control('pause')
            wait(lambda: arcs[0].is_cancel_requested and statuses[-1].state == 'paused')
            finish(arcs[0], 'canceled')
            assert len(arcs) == 1
            control('start')
            wait(lambda: len(arcs) == 2)
            assert arc_points(arcs[1]) == first
            for sector in range(1, 9):
                bearing = sector * math.pi / 2 + .08
                wait(lambda: len(arcs) == sector + 2)
                path = arc_points(arcs[-1])
                assert math.isclose(path[0][0], center[0] + radius * math.cos(sector * math.pi / 2))
                assert math.isclose(path[0][1], center[1] + radius * math.sin(sector * math.pi / 2))
                for x, y in path:
                    assert math.isclose(math.hypot(x-center[0], y-center[1]), radius, abs_tol=1.e-9)
                # Nav2 terminates the old action during preemption. The
                # client must already have sent the new arc before this.
                finish(arcs[-2], 'abort')
                assert len(poses) == 2
            assert arc_points(arcs[-1]) == first

            blocked = True
            bearing += math.pi / 2
            wait(lambda: arcs[-1].is_cancel_requested and statuses[-1].state == 'orbit_blocked')
            finish(arcs[-1], 'canceled')
            assert len(arcs) == 10
            blocked = False
            control('start')
            wait(lambda: len(arcs) == 11)
            emergency.publish(Bool(data=True))
            wait(lambda: arcs[-1].is_cancel_requested and statuses[-1].state == 'emergency')
            finish(arcs[-1], 'canceled')
            call(controls['start'], Trigger.Request(), False)
            emergency.publish(Bool(data=False))
            wait(lambda: statuses[-1].state == 'paused')
            control('start')
            wait(lambda: len(arcs) == 12 and statuses[-1].state == 'executing')
            control('stop')
            wait(lambda: arcs[-1].is_cancel_requested and statuses[-1].state == 'stopped')
            finish(arcs[-1], 'canceled')
            assert len(poses) == 2 and statuses[-1].point_name == 'center'
            control('start')
            wait(lambda: len(poses) == 3)
            assert xy(poses[-1].request.pose) == center
        finally:
            process.terminate()
            process.wait(timeout=5.)
            orbit_server.destroy()
            pose_server.destroy()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
