#!/usr/bin/env python3
"""Offscreen UI checks on an isolated ROS domain; never sends navigation goals."""
import math
import os
import copy
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
os.environ['ROS_DOMAIN_ID'] = '193'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))

from PyQt5 import QtCore, QtTest, QtWidgets
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path as NavigationPath
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rm_interfaces.msg import NavigationStatus
from rm_interfaces.srv import ConfigureOrbit
from nav_client_ui import NavigationConsole


class PathDisplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('path_display_test', parameter_overrides=[
            Parameter('ui_start_empty', value=True)])
        self.window = NavigationConsole(self.node)
        self.window.timer.stop()
        self.window.status_timer.stop()
        self.status = NavigationStatus()
        self.status.state = 'executing'
        self.status.mode = 'manual'
        self.status.target.goal_frame_id = 'map'
        self.status.target.goal_x = 4.
        self.status.target.goal_y = 6.
        self.window.receive_status(self.status)

    def tearDown(self):
        self.window.close()
        self.node.destroy_node()

    def plan(self, points=((0., 0.), (3., 4.)), frame='map'):
        msg = NavigationPath()
        msg.header.frame_id = frame
        msg.header.stamp = self.node.get_clock().now().to_msg()
        for x, y in points:
            p = PoseStamped()
            p.header = copy.deepcopy(msg.header)
            p.pose.position.x, p.pose.position.y = x, y
            msg.poses.append(p)
        return msg

    def test_path_geometry_and_distances(self):
        self.window.receive_plan(self.plan())
        item = self.window.map_view.plan_item
        end = item.path().elementAt(1)
        self.assertEqual((end.x, end.y), (3., -4.))
        self.assertTrue(item.pen().isCosmetic())
        self.assertEqual(item.pen().style(), QtCore.Qt.SolidLine)
        color = item.pen().color()
        self.assertEqual((color.red(), color.green()), (color.green(), color.blue()))
        self.assertIn('长度 5.00 m', self.window.plan_label.text())
        self.assertIn('末端距目标 2.24 m', self.window.plan_label.text())
        self.window.receive_plan(self.plan(((1., 1.), (2., 2.))))
        self.assertIs(item, self.window.map_view.plan_item)

    def test_stale_and_empty_paths(self):
        self.window.receive_plan(self.plan())
        self.window.plan_received -= 3.
        self.window.refresh_plan()
        self.assertEqual(self.window.map_view.plan_item.pen().style(), QtCore.Qt.DashLine)
        self.assertIn('已过期', self.window.plan_label.text())
        old = self.plan()
        old.header.stamp.sec -= 10
        self.window.receive_plan(old)
        self.assertIn('已过期', self.window.plan_label.text())
        self.window.receive_plan(self.plan(()))
        self.assertTrue(self.window.map_view.plan_item.path().isEmpty())

    def test_target_change_and_completion_clear_path(self):
        self.window.receive_plan(self.plan())
        self.status.target.goal_x = 7.
        self.window.receive_status(self.status)
        self.assertTrue(self.window.map_view.plan_item.path().isEmpty())
        self.window.receive_plan(self.plan())
        self.status.state = 'complete'
        self.window.receive_status(self.status)
        self.window.receive_plan(self.plan())
        self.assertTrue(self.window.map_view.plan_item.path().isEmpty())

    def test_transform_and_invalid_frames(self):
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = 10.
        transform.transform.rotation.z = math.sin(math.pi / 4)
        transform.transform.rotation.w = math.cos(math.pi / 4)
        self.window.buffer.set_transform_static(transform, 'test')
        self.window.receive_plan(self.plan(((0., 0.), (2., 0.)), 'odom'))
        end = self.window.map_view.plan_item.path().elementAt(1)
        self.assertAlmostEqual(end.x, 10.)
        self.assertAlmostEqual(end.y, -2.)
        self.window.receive_plan(self.plan(frame='missing_frame'))
        self.assertTrue(self.window.map_view.plan_item.path().isEmpty())
        self.assertIn('暂不能显示', self.window.plan_label.text())
        mixed = self.plan()
        mixed.poses[-1].header.frame_id = 'odom'
        self.window.receive_plan(mixed)
        self.assertTrue(self.window.map_view.plan_item.path().isEmpty())
        self.window.receive_plan(self.plan(((0., 0.), (float('nan'), 2.))))
        self.assertTrue(self.window.map_view.plan_item.path().isEmpty())

    def test_actual_goal_distance_and_stale_localization(self):
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.transform.translation.x = 1.
        transform.transform.translation.y = 2.
        transform.transform.rotation.w = 1.
        self.window.buffer.set_transform(transform, 'test')
        self.window.refresh_pose()
        self.assertIn('5.00 m', self.window.goal_distance_label.text())
        self.window.buffer.clear()
        transform.header.stamp.sec -= 2
        self.window.buffer.set_transform(transform, 'test')
        self.window.refresh_pose()
        self.assertNotIn('5.00 m', self.window.goal_distance_label.text())

    def test_real_plan_subscription(self):
        publisher = self.node.create_publisher(NavigationPath, '/plan', 1)
        deadline = time.monotonic() + 5.
        msg = self.plan()
        while self.window.plan is None and time.monotonic() < deadline:
            publisher.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.assertIsNotNone(self.window.plan)
        self.assertEqual(self.window.map_view.plan_item.path().elementCount(), 2)

    def test_fault_and_recovery_status_are_visible(self):
        self.status.state = 'waiting_observations'
        self.status.message = '全局观测异常，已停车'
        self.window.receive_status(self.status)
        self.assertIn('观测异常', self.window.state_label.text())
        self.window.receive_recovery(String(data='{"state":"waiting_motion","attempts":0,"reason":"CAN 发送失败"}'))
        self.assertIn('CAN 通信异常', self.window.recovery_label.text())
        self.window.receive_recovery(String(data='{"state":"exhausted","attempts":3,"reason":""}'))
        self.assertIn('已耗尽', self.window.recovery_label.text())

    def test_orbit_configuration_round_trip_and_preview(self):
        self.window.mode.setCurrentIndex(self.window.mode.findData('orbit'))
        self.window.add_point(values=('center', 3., -2., 0.))
        self.window.add_point(values=('other', 7., -3., 0.))
        self.window.table.selectRow(0)
        self.window.orbit_radius.setValue(1.4)
        rings = [item for item in self.window.map_view.overlays
                 if isinstance(item, QtWidgets.QGraphicsEllipseItem) and item.pen().style() == QtCore.Qt.DashLine]
        self.assertEqual(len(rings), 1)
        ring = rings[0]
        self.assertAlmostEqual(ring.rect().width(), 2.8)
        self.assertEqual(ring.rect().center(), QtCore.QPointF(3., 2.))
        with patch.object(self.window, 'request') as send:
            self.window.apply_config()
        self.assertEqual(send.call_args.args[1].point_names, ['center'])
        with tempfile.TemporaryDirectory() as dirname:
            path = str(Path(dirname) / 'orbit.yaml')
            with patch.object(QtWidgets.QFileDialog, 'getSaveFileName', return_value=(path, '')):
                self.window.save_file()
            self.window.mode.setCurrentIndex(self.window.mode.findData('test'))
            self.window.orbit_radius.setValue(2.)
            self.window.load_file(path)
        self.assertEqual(self.window.mode.currentData(), 'orbit')
        self.assertAlmostEqual(self.window.orbit_radius.value(), 1.4)
        with patch.object(self.window, 'request') as send:
            self.window.apply_config()
        client, request, _ = send.call_args.args
        self.assertIs(client, self.window.configure_orbit)
        self.assertIsInstance(request, ConfigureOrbit.Request)
        self.assertEqual(request.point_names, ['center'])
        self.assertAlmostEqual(request.orbit_radius, 1.4)

    def test_click_through_mode_and_start_without_status(self):
        requests = []

        def configure(request, response):
            requests.append((request.point_names, request.orbit_radius))
            response.success = True
            response.message = '配置已应用'
            return response

        def start(request, response):
            requests.append('started')
            response.success = True
            response.message = '正在等待目标'
            return response

        self.node.create_service(ConfigureOrbit, '/navigation/client/configure_orbit', configure)
        self.node.create_service(Trigger, '/navigation/client/start', start)
        self.window.show()
        self.window.last_status = -math.inf
        self.window.refresh_pose()
        combo = self.window.mode
        self.assertFalse(self.window.orbit_radius.isEnabled())
        QtTest.QTest.mouseClick(combo, QtCore.Qt.LeftButton,
                                pos=QtCore.QPoint(combo.width()-8, combo.height()//2))
        QtTest.QTest.qWait(550)
        entry = combo.model().index(combo.findData('orbit'), 0)
        popup = combo.view()
        option = popup.visualRect(entry).center()
        QtTest.QTest.mouseMove(popup.viewport(), option)
        QtTest.QTest.mouseClick(popup.viewport(), QtCore.Qt.LeftButton, pos=option)
        self.assertEqual(combo.currentData(), 'orbit')
        self.assertFalse(popup.isVisible())
        add = next(button for button in self.window.findChildren(QtWidgets.QPushButton)
                   if button.text() == '添加')
        QtTest.QTest.mouseClick(add, QtCore.Qt.LeftButton)
        self.assertEqual(self.window.table.rowCount(), 1)
        self.assertTrue(self.window.orbit_radius.isEnabled())
        QtTest.QTest.mouseClick(self.window.orbit_radius_plus, QtCore.Qt.LeftButton)
        self.assertAlmostEqual(self.window.orbit_radius.value(), 1.05)
        ring = self.window.map_view.overlays[-1]
        self.assertAlmostEqual(ring.rect().width(), 2.10)

        self.window.timer.start(20)
        deadline = time.monotonic()+3.
        while not self.window.configure_orbit.service_is_ready() and time.monotonic() < deadline:
            QtTest.QTest.qWait(25)
        self.assertIn('状态未更新', self.window.connected.text())
        self.assertTrue(self.window.start.isEnabled())
        QtTest.QTest.mouseClick(self.window.start, QtCore.Qt.LeftButton)
        deadline = time.monotonic()+3.
        while (self.window.busy or len(requests)<2) and time.monotonic() < deadline:
            QtTest.QTest.qWait(25)
        self.assertEqual(requests, [(['p1'], 1.05), 'started'])
        self.assertIn('正在等待目标', self.window.action_feedback.text())
        self.assertTrue(self.window.start.isEnabled())
        self.assertIn('已应用半径 1.05 米', self.window.orbit_radius_hint.text())

        radius_edit = self.window.orbit_radius.lineEdit()
        radius_edit.setFocus()
        radius_edit.selectAll()
        QtTest.QTest.keyClicks(radius_edit, '1.65')
        QtTest.QTest.mouseClick(self.window.start, QtCore.Qt.LeftButton)
        deadline = time.monotonic()+3.
        while (self.window.busy or len(requests)<4) and time.monotonic() < deadline:
            QtTest.QTest.qWait(25)
        self.assertEqual(requests[-2:], [(['p1'], 1.65), 'started'])
        self.assertIn('已应用半径 1.65 米', self.window.orbit_radius_hint.text())

    def test_command_send_failure_leaves_controls_usable(self):
        client = Mock()
        client.service_is_ready.return_value = False
        self.window.request(client, Trigger.Request(), Mock())
        self.assertIn('未连接', self.window.action_feedback.text())
        client.service_is_ready.return_value = True
        client.call_async.side_effect = RuntimeError('test transport failure')
        self.window.request(client, Trigger.Request(), Mock())
        self.assertIn('请求未能发送', self.window.action_feedback.text())
        self.assertFalse(self.window.busy)
        self.assertTrue(self.window.start.isEnabled())


if __name__ == '__main__':
    unittest.main(verbosity=2)
