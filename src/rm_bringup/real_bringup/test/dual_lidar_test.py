#!/usr/bin/env python3
"""Test the mirrored observation and the two independent safety timeouts."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from accumulated_scan import AccumulatedScan, deskew_planar
from spin_navigation_adapter import SpinNavigationAdapter


class DualLidarTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=['--ros-args', '-p', 'dual_lidar:=true', '-p', 'close_wall_mode:=true'])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_mirrored_origin_and_self_returns(self):
        node = AccumulatedScan()
        self.addCleanup(node.destroy_node)
        node.input_frame = 'livox_secondary_frame'
        mount = TransformStamped()
        mount.transform.translation.y = -.22157
        mount.transform.translation.z = .33018
        mount.transform.rotation.x = math.sin(.7854/2)
        mount.transform.rotation.w = math.cos(.7854/2)
        identity = TransformStamped()
        identity.transform.rotation.w = 1.
        node.buffer = SimpleNamespace(lookup_transform=lambda target, *_:
                                      mount if target == 'base_link' else identity)
        stamp = Time(seconds=10)
        msg = create_cloud_xyz32(Header(frame_id=node.input_frame, stamp=stamp.to_msg()),
                                 [[0., 0., 0.], [.15, 0., 0.], [0., -.8, .8]])
        points, end, _ = node.body_points(msg, stamp)
        self.assertEqual(end, stamp)
        np.testing.assert_allclose(node.clearing_origin, [0., -.22157, .33018])
        np.testing.assert_allclose(points, [[0., -.22157-.8*math.sqrt(2), .33018]], atol=5e-6)

    def test_planar_motion_uses_acquisition_time(self):
        start = (np.eye(3), np.zeros(3))
        end = (np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]), np.array([1., 0., 0.]))
        # A fixed object at world (2, 0) while the chassis advances and turns 90 degrees.
        mid = 1.5/math.sqrt(2)
        samples = np.array([[2., 0., .2], [mid, -mid, .2], [0., -1., .2]])
        corrected = deskew_planar(samples, np.array([0., .5, 1.]), start, end)
        np.testing.assert_allclose(corrected, [[0., -1., .2]]*3, atol=1e-8)

    def test_default_spin_covers_padded_corners(self):
        node = SpinNavigationAdapter()
        self.addCleanup(node.destroy_node)
        geometry = node.geometry
        self.assertAlmostEqual(geometry.spin_radius, math.hypot(.31025, .31025))
        self.assertFalse(geometry.spin_clear([(.30, .28)], 0.))
        self.assertTrue(geometry.spin_clear([(.45, .0)], 0.))

    def test_missing_secondary_and_close_right_obstacle(self):
        node = SpinNavigationAdapter()
        self.addCleanup(node.destroy_node)
        now = [10.]
        node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=now[0]))
        node.elapsed_clock = lambda: now[0]
        velocities, permissions = [], []
        node.cmd_pub = SimpleNamespace(publish=velocities.append)
        node.permission_pub = SimpleNamespace(publish=permissions.append)
        node.footprint_pubs = []

        def scan(source, distance):
            msg = LaserScan(angle_min=-math.pi/2, angle_increment=.01,
                            range_min=.05, range_max=10., ranges=[distance])
            msg.header = Header(frame_id='base_link', stamp=Time(seconds=now[0]).to_msg())
            node.scan_cb(msg, source)

        def attempt():
            node.odom_receipt = node.stamp_seconds = now[0]
            command = Twist()
            command.linear.y = -.3
            node.command_cb(command)
            node.tick()
            return velocities[-1].linear.y, permissions[-1].data

        scan('primary', 2.)
        self.assertEqual(attempt(), (0., False))
        scan('secondary', .28)
        self.assertEqual(attempt(), (0., False))
        scan('secondary', 2.)
        self.assertEqual(attempt(), (-.3, True))
        now[0] += .6
        scan('primary', 2.)
        self.assertEqual(attempt(), (0., False))
        scan('secondary', 2.)
        self.assertEqual(attempt(), (-.3, True))
        now[0] += .6
        scan('secondary', 2.)
        self.assertEqual(attempt(), (0., False))


if __name__ == '__main__':
    unittest.main()

