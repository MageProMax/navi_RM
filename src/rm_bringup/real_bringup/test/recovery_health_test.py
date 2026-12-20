#!/usr/bin/env python3
"""Exercise actual arbiter output under observation and transport faults."""
import json
import math
import os
from pathlib import Path
import sys
import time
import unittest

assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 100, 'Use isolated ROS domain'
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from rm_interfaces.msg import NavigationStatus
from spin_navigation_adapter import SpinNavigationAdapter
from navigation_recovery import Grid
from robot_geometry import RobotGeometry


class RecoveryHealthTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=['--ros-args', '-p', 'recovery.enabled:=true',
                        '-p', 'rectangular_spin:=false',  # Calibrated circular profile
                        '-p', 'require_transport_ready:=true',
                        '-p', 'require_observation_health:=true'])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = SpinNavigationAdapter()
        for timer in self.node.timers:
            timer.cancel()
        self.now = 100.
        self.node.elapsed_clock = lambda: self.now
        self.driver = Node('health_output_probe')
        self.outputs = []
        self.permissions = []
        self.sub = self.driver.create_subscription(Twist, '/cmd_vel', self.outputs.append, 10)
        self.perm = self.driver.create_subscription(Bool, '/spin_motion_permitted', self.permissions.append, 10)
        self.states = []
        self.state_sub = self.driver.create_subscription(String, '/navigation/recovery_status',
            lambda m: self.states.append(json.loads(m.data)), 10)
        self.refresh()

    def tearDown(self):
        self.node.destroy_node()
        self.driver.destroy_node()

    def refresh(self, local=True, global_=True, transport=True):
        n = self.node
        for key, good in [('local', local), ('global', global_), ('transport', transport)]:
            n.health_cb(key, Bool(data=good))
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.header.stamp = n.get_clock().now().to_msg()
        odom.pose.pose.orientation.w = 1.
        n.odom_cb(odom)
        status = NavigationStatus()
        status.state = 'executing'
        status.mode = 'manual'
        status.target.goal_frame_id = 'odom'
        status.target.goal_x = 2.
        n.client_cb(status)
        n.recovery_grid = Grid(np.zeros((100, 100)), .1, (-5., -5., 0.))
        n.grid_receipt = self.now
        n.grid_stamp = n.scan_stamp = n.get_clock().now().nanoseconds * 1e-9
        n.scan_points = [(3., 0.)]

    def output(self):
        # Only the probe executor runs here. Drive the arbiter timer explicitly.
        end = time.monotonic() + .06
        while time.monotonic() < end:
            self.node.tick()
            rclpy.spin_once(self.driver, timeout_sec=.005)
        self.assertTrue(self.outputs)
        return self.outputs[-1]

    def assert_stopped(self):
        msg = self.output()
        self.assertEqual((msg.linear.x, msg.linear.y, msg.angular.z), (0., 0., 0.))
        self.assertFalse(self.permissions[-1].data)

    def test_global_outage_never_starts_spin_and_restart_timer(self):
        self.output()
        self.now += 9.
        self.refresh(global_=False)
        self.assert_stopped()
        self.assertEqual(self.node.recovery_decision.state, 'waiting_observations')
        self.assertEqual(self.node.recovery.attempts, 0)
        self.now += 20.
        self.refresh()
        self.output()
        self.assertEqual(self.node.recovery_decision.state, 'monitoring')
        self.assertEqual(self.node.recovery.attempts, 0)

    def test_healthy_stall_still_recovers_but_fault_interrupts(self):
        self.output()
        self.now += 9.
        self.refresh()
        self.assertGreater(self.output().angular.z, 0.)
        self.assertEqual(self.node.recovery_decision.state, 'spin')
        self.refresh(local=False)
        self.assert_stopped()
        self.assertFalse(self.node.recovery_decision.active)
        self.assertEqual(self.node.recovery_decision.state, 'waiting_observations')

    def test_continuous_spin_stays_enabled_during_recovery(self):
        node = self.node
        node.continuous_spin_enabled = True
        self.output()
        self.now += 9.
        self.refresh()
        self.assertEqual(self.output().angular.z, 0.)
        self.assertTrue(self.permissions[-1].data)
        self.assertEqual(node.recovery_decision.state, 'spin')

        self.now += .2
        self.refresh()
        node.scan_points = [(node.geometry.spin_radius - .01, 0.)]
        self.assert_stopped()
        self.assertFalse(node.recovery_decision.active)

    def test_continuous_spin_preserves_retreat_direction(self):
        node = self.node
        node.continuous_spin_enabled = True
        node.close_wall_mode = True
        node.footprint_pubs = []
        node.recovery.state = 'retreat'
        node.recovery.goal = node.task_key
        node.recovery.start_pose = (0., 0., 0.)
        node.recovery.started = self.now
        node.recovery.direction = (-1., 0.)
        node.recovery.distance = .2
        node.scan_points = [(-2., y) for y in (-.7, 0., .7)]
        output = self.output()
        self.assertEqual(node.recovery_decision.state, 'retreat')
        self.assertTrue(self.permissions[-1].data)
        self.assertAlmostEqual(output.linear.x, -.08)
        self.assertAlmostEqual(output.linear.y, 0.)

        # The retreat decision remains cached while the chassis heading changes.
        node.yaw = math.pi / 2
        node.scan_points = [(x, 2.) for x in (-.7, 0., .7)]
        output = self.output()
        self.assertTrue(self.permissions[-1].data)
        self.assertAlmostEqual(output.linear.x, 0.)
        self.assertAlmostEqual(output.linear.y, .08)

    def test_continuous_spin_stays_enabled_when_path_is_restored(self):
        node = self.node
        node.continuous_spin_enabled = True
        self.output()
        self.now += 9.
        self.refresh()
        self.output()
        self.assertEqual(node.recovery_decision.state, 'spin')

        node.path = [(0., 0.), (1., 0.)]
        node.path_receipt = self.now
        node.path_stamp = node.scan_stamp
        node.recovery_tick_time = -math.inf
        self.output()
        self.assertEqual(node.recovery_decision.state, 'replanning')
        self.assertTrue(self.permissions[-1].data)

    def test_transport_fault_and_no_cached_motion_replay(self):
        command = Twist()
        command.linear.x = .2
        self.node.command_cb(command)
        self.assertGreater(self.output().linear.x, 0.)
        self.refresh(transport=False)
        self.node.command_cb(command)
        self.assert_stopped()
        self.assertEqual(self.node.recovery_decision.state, 'waiting_motion')
        self.refresh()
        self.assertEqual(self.output().linear.x, 0.)
        self.node.command_cb(command)
        self.assertGreater(self.output().linear.x, 0.)

    def test_idle_spin_permission_and_rotating_translation(self):
        node = self.node
        node.close_wall_mode = True
        node.footprint_pubs = []
        self.refresh(transport=False)
        self.assert_stopped()
        self.refresh()
        idle = self.output()
        self.assertTrue(self.permissions[-1].data)
        self.assertEqual((idle.linear.x, idle.linear.y, idle.angular.z), (0., 0., 0.))

        node.automatic_spin_active = True
        node.yaw = math.pi / 2
        command = Twist()
        command.linear.x = .2
        node.command_cb(command)
        moving = self.output()
        self.assertTrue(self.permissions[-1].data)
        self.assertAlmostEqual(moving.linear.x, 0.)
        self.assertAlmostEqual(moving.linear.y, -.2)
        node.scan_guard = True
        node.exploration_yaw = -.3
        node.exploration_yaw_receipt = self.now
        self.assertAlmostEqual(self.output().angular.z, -.3)
        node.scan_guard = False

        node.scan_points = [(0., node.geometry.spin_radius + .01), (3., 0.)]
        self.output()
        self.assertTrue(self.permissions[-1].data)

        self.refresh()
        node.yaw = math.pi / 2
        node.scan_points = [(0., node.geometry.spin_radius - .01), (3., 0.)]
        moving = self.output()
        self.assertFalse(self.permissions[-1].data)
        self.assertAlmostEqual(moving.linear.x, 0.)
        self.assertAlmostEqual(moving.linear.y, -.2)

        node.command_cb(Twist())
        self.refresh(transport=False)
        self.assert_stopped()
        self.refresh()
        self.output()
        self.assertTrue(self.permissions[-1].data)

    def test_calibrated_circular_profile_uses_half_length(self):
        geometry = self.node.geometry
        radius = .29025
        self.assertEqual((geometry.length, geometry.width), (.5805, .5805))
        self.assertAlmostEqual(geometry.spin_radius, radius)
        self.assertAlmostEqual(self.node.recovery.config.radius, radius)
        polygon = geometry.footprint(0., spinning=True)
        midpoints = (polygon + np.roll(polygon, 1, axis=0)) / 2.
        np.testing.assert_allclose(np.linalg.norm(midpoints, axis=1), radius)
        self.assertAlmostEqual(RobotGeometry(length=.5805, width=.61).spin_radius, radius)
        self.assertAlmostEqual(RobotGeometry(rectangular_spin=True).spin_radius,
                               math.hypot(.31025, .31025))

    def test_spin_priority_limits_translation_before_narrow_passage(self):
        node = self.node
        node.close_wall_mode = True
        node.continuous_spin_enabled = True
        node.footprint_pubs = []
        node.scan_points = [(.30, .28), (2., 0.)]
        self.assertTrue(node.geometry.spin_clear(node.scan_points, 0.))
        command = Twist()
        command.linear.x = .6
        node.command_cb(command)
        self.assertLess(self.output().linear.x, .6)
        self.assertTrue(self.permissions[-1].data)
        self.assertTrue(node.footprint_state[0])

        node.scan_points = [(.10, .27), (2., 0.)]
        node.automatic_spin_active = True
        self.assertAlmostEqual(self.output().linear.x, 0.)
        self.assertFalse(self.permissions[-1].data)

        node.automatic_spin_active = False
        self.assertAlmostEqual(self.output().linear.x, 0.)
        self.assertFalse(self.permissions[-1].data)
        self.assertTrue(node.footprint_state[0])
        self.refresh()
        self.assertAlmostEqual(self.output().linear.x, .6)
        self.assertTrue(self.permissions[-1].data)

    def test_spin_remains_permitted_during_gap_in_navigation_commands(self):
        node = self.node
        node.continuous_spin_enabled = True
        node.close_wall_mode = True
        node.footprint_pubs = []
        command = Twist()
        command.linear.x = .3
        node.command_cb(command)
        self.assertAlmostEqual(self.output().linear.x, .3)

        for _ in range(2):
            self.now += .15
            self.refresh()
        self.assertAlmostEqual(self.output().linear.x, 0.)
        self.assertTrue(self.permissions[-1].data)

        node.stop_cb(Bool(data=True))
        self.assert_stopped()
        node.stop_cb(Bool(data=False))
        self.assert_stopped()

    def test_idle_spin_resumes_after_localization_recovers_without_nav_command(self):
        node = self.node
        node.continuous_spin_enabled = True
        node.require_registration_health = True
        node.health_cb('localization', Bool(data=True))
        command = Twist()
        command.linear.x = .3
        node.command_cb(command)
        self.assertGreater(self.output().linear.x, 0.)
        node.health_cb('localization', Bool(data=False))
        self.assert_stopped()

        node.client_status.active = False
        node.client_status.state = 'complete'
        node.client_cb(node.client_status)
        node.health_cb('localization', Bool(data=True))
        idle = self.output()
        self.assertEqual((idle.linear.x, idle.linear.y), (0., 0.))
        self.assertTrue(self.permissions[-1].data)

    def test_inflated_cell_reports_observed_gap_while_holding(self):
        n = self.node
        n.close_wall_mode = True
        n.footprint_pubs = []
        data = np.zeros((100, 100), dtype=np.uint8)
        data[50, 50] = 253
        for elapsed in (0., 2., 10.):
            self.now = 100. + elapsed
            self.refresh()
            n.recovery_grid = Grid(data, .1, (-5., -5., 0.))
            n.scan_points = [(0., n.geometry.width / 2 + .12), (2., 0.)]
            self.assert_stopped()
            self.assertEqual(n.recovery_decision.state, 'holding_map_overlap')
            self.assertFalse(n.recovery_decision.active)
            self.assertEqual(n.recovery.attempts, 0)
            self.assertIn('253', n.recovery_decision.reason)
            self.assertIn('12 厘米', n.recovery_decision.reason)
        n.scan_points = [(0., n.geometry.width / 2 + .01), (2., 0.)]
        n.recovery_tick_time = -math.inf
        self.assert_stopped()
        self.assertEqual(n.recovery_decision.state, 'confirming_overlap')
        self.assertIn('1 厘米', n.recovery_decision.reason)

    def test_physical_speed_at_destination_and_restart_after_stop(self):
        n=self.node
        n.approach_time=1.
        n.nav_linear_velocity_scale=4.
        status=n.client_status
        status.active=True
        status.target.goal_x=.3
        status.target.goal_y=.4
        status.distance_remaining=0.  # Nav2 feedback can be zero before a valid path.
        n.client_cb(status)
        cmd=Twist()
        cmd.linear.x=.3
        cmd.linear.y=.4
        n.command_cb(cmd)
        n.previous_output_speed=2.
        moving=self.output()
        self.assertAlmostEqual(moving.linear.x,.3)
        self.assertAlmostEqual(moving.linear.y,.4)
        n.health_cb('global',Bool(data=False))
        self.assert_stopped()
        self.now+=.02
        n.health_cb('global',Bool(data=True))
        n.command_cb(cmd)
        moving=self.output()
        self.assertAlmostEqual(math.hypot(moving.linear.x,moving.linear.y),.02)
        status.active=False
        status.state='complete'
        n.client_cb(status)
        self.now+=.02
        moving=self.output()
        self.assertLessEqual(math.hypot(moving.linear.x,moving.linear.y),.020001)
        # Continuous orbit paths have no terminal approach at a sector boundary.
        status.active=True
        status.mode='orbit'
        status.state='executing'
        n.client_cb(status)
        odom=n.last_odom[0]
        odom.header.stamp=n.get_clock().now().to_msg()
        n.odom_cb(odom)
        moving=self.output()
        self.assertAlmostEqual(math.hypot(moving.linear.x,moving.linear.y),2.)

    def test_clearance_braking_preserves_hard_limits_and_open_lane_speed(self):
        n = self.node
        n.close_wall_mode = n.approach_active = True
        n.approach_time = n.approach_accel = n.clearance_time = 1.
        n.approach_goal = (8., 0.)
        scan = LaserScan()
        scan.header.frame_id = 'base_link'
        scan.angle_min = math.pi / 2 - .01
        scan.angle_increment, scan.range_max = .01, 10.
        scan.ranges = [float('nan'), 1.28, float('inf'), 4.]
        n.scan_cb(scan)
        n.previous_output_speed, n.output_time = 1.5, self.now
        def tick_after(speed):
            self.now += .02
            n.client_receipt = self.now
            cmd = Twist()
            cmd.linear.y = speed
            n.limit_goal_approach(cmd, self.now, False)
            return cmd.linear.y
        self.assertAlmostEqual(tick_after(2.), 1.48)
        for _ in range(50):
            speed = tick_after(2.)
        self.assertAlmostEqual(speed, 1.28 - (n.geometry.padded_corner_radius + .06))
        self.assertAlmostEqual(tick_after(.2), .2)
        self.assertAlmostEqual(tick_after(0.), 0.)
        # A close return behind and one outside the forward corridor must
        # leave a free straightaway at cruise speed.
        scan.angle_min, scan.angle_increment = -math.pi / 2, math.pi / 2
        scan.ranges = [.6, .7]
        n.scan_cb(scan)
        self.assertAlmostEqual(tick_after(2.), .02)
        for _ in range(105):
            speed = tick_after(2.)
        self.assertAlmostEqual(speed, 2.)

    def test_close_return_eases_turn_with_a_gap_in_scan_support(self):
        n = self.node
        n.close_wall_mode = n.approach_active = True
        n.approach_time = n.approach_accel = 1.
        n.clearance_time = .75
        n.approach_goal = (8., 0.)
        n.previous_output_speed, n.output_time = 2., self.now
        scan = LaserScan()
        scan.header.frame_id = 'base_link'
        scan.angle_increment, scan.range_max = .01, 10.
        scan.ranges = [.64]
        scan.header.stamp.sec = 100
        n.scan_cb(scan)
        scan.ranges = [4.]
        for frame in range(26):
            self.refresh()
            scan.header.stamp.nanosec = (frame + 1) * 20_000_000
            n.scan_cb(scan)
            self.assertEqual(len(n.scan_points), 1)
            self.assertEqual(len(n.clearance_points), 2)
            n.client_status.active = True
            n.client_status.target.goal_x = 8.
            n.client_cb(n.client_status)
            command = Twist()
            command.linear.x = 2.*math.cos(.04*frame)
            command.linear.y = 2.*math.sin(.04*frame)
            n.command_cb(command)
            n.client_receipt = self.now
            n.limit_goal_approach(command, self.now, False)
            self.now += .02
        self.assertAlmostEqual(n.previous_output_speed, 1.5, delta=.07)
        self.now += 1.
        self.refresh()
        straight = Twist()
        straight.linear.x = 2.
        n.command_cb(straight)
        self.assertEqual(n.translation_turn_rate, 0.)
        scan.header.stamp.sec = 102
        n.scan_cb(scan)
        self.assertEqual(len(n.clearance_points), 1)

    def test_parallel_wall_margin_and_turn_direction(self):
        n = self.node
        n.clearance_time = .75
        cmd = Twist()
        cmd.linear.x = 2.
        def preview(y):
            n.clearance_points = np.array([[.35, y], [.5, y], [.7, y]])
            n.isolated_near = np.zeros(3, dtype=bool)
            return min(2., n.directional_cruise_limit(cmd, 2.))

        half = n.geometry.width/2 + n.geometry.padding
        self.assertAlmostEqual(preview(half), .65)
        self.assertAlmostEqual(preview(half+.03), (.65+2.)/2)
        self.assertEqual(preview(half+.07), 2.)
        n.scan_stamp = 10.
        n.near_scan_history.append((10., n.clearance_points, n.isolated_near))
        n.translation_turn_rate = -2.
        self.assertEqual(preview(half+.10), 2.)
        n.translation_turn_rate = 2.
        self.assertLessEqual(preview(half+.10), n.approach_accel/2.)
        n.translation_turn_rate = 0.
        n.yaw_rate = .5
        self.assertEqual(preview(half+.10), 2.)
        self.assertAlmostEqual(preview(n.geometry.spin_radius), .65)

    def test_wall_returns_and_intermittent_echo_are_distinct_across_scans(self):
        n = self.node
        n.clearance_time = .75
        scan = LaserScan()
        scan.header.frame_id = 'base_link'
        scan.header.stamp.sec = 10
        scan.angle_min, scan.angle_increment, scan.range_max = 0., .06, 10.
        scan.ranges = [.60, .61, .60, 3., .55]
        n.scan_cb(scan)
        np.testing.assert_array_equal(n.isolated_near, [False, False, False, False, True])
        scan.header.stamp.nanosec = 100_000_000
        scan.ranges = [4.]
        n.scan_cb(scan)
        np.testing.assert_array_equal(n.isolated_near, [False, False, False, False, True])

    def test_missing_heartbeats_hold_even_when_map_and_scan_are_fresh(self):
        self.node.health['global'] = (True, self.now - 2.)
        self.assert_stopped()
        self.assertEqual(self.node.recovery_decision.state, 'waiting_observations')
        self.refresh()
        self.node.health['transport'] = (True, self.now - 1.)
        self.node.recovery_tick_time = -math.inf
        self.assert_stopped()
        self.assertEqual(self.node.recovery_decision.state, 'waiting_motion')

    def test_localization_quality_blocks_motion_and_drops_cached_command(self):
        self.node.require_tracking_health = True
        self.node.require_registration_health = True
        self.node.health_cb('tracking', Bool(data=True))
        self.node.health_cb('localization', Bool(data=True))
        command = Twist()
        command.linear.x = .2
        self.node.command_cb(command)
        self.assertGreater(self.output().linear.x, 0.)
        for key in ('tracking', 'localization'):
            self.node.health_cb(key, Bool(data=False))
            self.assert_stopped()
            self.assertEqual(self.node.recovery_decision.state, 'waiting_localization')
            self.assertEqual(self.node.recovery.attempts, 0)
            self.node.health_cb(key, Bool(data=True))
            self.assertEqual(self.output().linear.x, 0., 'Old motion replayed after quality recovery')
            self.refresh()  # Keep odometry fresh while testing a separate quality gate.
            self.node.command_cb(command)
            self.assertGreater(self.output().linear.x, 0.)
        self.node.health['localization'] = (True, self.now - .6)
        self.node.recovery_tick_time = -math.inf
        self.assert_stopped()

    def test_restraint_with_valid_path_keeps_translation(self):
        command = Twist()
        command.linear.x = .2
        for elapsed in (0., 9., 30., 120.):
            self.now = 100. + elapsed
            self.refresh()
            self.node.path = [(0., 0.), (1., 0.), (2., 0.)]
            self.node.path_receipt = self.now
            self.node.path_stamp = self.node.scan_stamp
            self.node.command_cb(command)
            output = self.output()
            self.assertGreater(output.linear.x, 0.)
            self.assertEqual(output.angular.z, 0.)
            self.assertEqual(self.node.recovery.attempts, 0)
            self.assertEqual(self.node.recovery_decision.state, 'monitoring')

    def test_restored_path_interrupts_no_path_spin(self):
        self.output()
        self.now += 9.
        self.refresh()
        self.assertGreater(self.output().angular.z, 0.)
        self.node.path = [(0., 0.), (1., 0.)]
        self.node.path_receipt = self.now
        self.node.path_stamp = self.node.scan_stamp
        self.node.recovery_tick_time = -math.inf
        self.output()
        self.assertEqual(self.node.recovery_decision.state, 'replanning')
        self.assertFalse(self.node.recovery_decision.active)


if __name__ == '__main__':
    unittest.main(verbosity=2)
