#!/usr/bin/env python3
"""VECTOR desktop console. Commands go through the shared navigation client."""
import signal
import sys, math, time, re, threading
from pathlib import Path
import yaml
from PyQt5 import QtCore as C, QtWidgets as W
from PyQt5.QtCore import Qt
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
from rm_interfaces.msg import Goal
from rm_interfaces.srv import ConfigurePatrol, ConfigureOrbit
from interface.srv import Relocalize, SaveMaps
from ament_index_python.packages import get_package_share_directory
from station.layout import Layout
from station.tasks import Tasks
from station.dashboard import Dashboard
from station.telemetry import Telemetry


class NavigationConsole(Layout, Tasks, Dashboard, W.QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.bus = Telemetry(node)
        self.last_client_state = None
        self.busy = False
        self.applied = False
        self.editor_revision = 0
        self.path = ""
        self.run_start = None
        self.last_yaw = None
        self.pending_stop = None
        self.last_status = None
        self.exploring = (
            node.declare_parameter("navigation_mode", "prior").value == "explore"
        )
        self.sim = node.get_parameter("use_sim_time").value
        self.reloc = node.create_client(Relocalize, "/localizer/relocalize")
        self.clients = {
            name: node.create_client(Trigger, "/navigation/client/" + name)
            for name in ["start", "pause", "stop"]
        }
        self.configure_orbit = node.create_client(ConfigureOrbit, "/navigation/client/configure_orbit")
        self.configure = node.create_client(
            ConfigurePatrol, "/navigation/client/configure"
        )
        self.decision = node.create_client(
            ConfigurePatrol, "/navigation/decision/configure"
        )
        self.emergency = node.create_publisher(Bool, "/emergency_stop", 10)

        self.maps = node.create_client(SaveMaps, "/pgo/save_maps")
        self.map_pending = False
        self.build_ui()
        default = node.declare_parameter(
            "patrol_file",
            str(
                Path(get_package_share_directory("nav_plan"))
                / "config/patrol/custom_room_test.yaml"
            ),
        ).value
        empty = node.declare_parameter("ui_start_empty", False).value
        if self.exploring:
            self.mode.setCurrentIndex(self.mode.findData("explore"))
        elif empty and not node.get_parameter("use_sim_time").value:
            self.mode.setCurrentIndex(self.mode.findData("manual"))
        elif not empty and Path(default).is_file():
            self.load_file(default)
        self.changed()
        self.note("双击地图标点 · 右键拖动旋转 · F 复位 · F12 急停")
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.start(16)
        self.slow = C.QTimer(self)
        self.slow.timeout.connect(self.monitor_tick)
        self.slow.start(100)
        self.monitor_tick()

    def export_map(self):
        parent = W.QFileDialog.getExistingDirectory(self, "选择存放地图快照的父目录")
        if parent:
            self.save_snapshot(Path(parent))

    def save_snapshot(self, parent):
        if (
            self.map_pending
            or not self.maps.service_is_ready()
            or not self.bus.data("mapping", math.inf)
        ):
            self.note("请等待在线建图就绪")
            return
        try:
            out = parent / time.strftime("map_%Y%m%d_%H%M%S")
            out.mkdir(exist_ok=False)
            future = self.maps.call_async(
                SaveMaps.Request(file_path=str(out), save_patches=False)
            )
        except (OSError, RuntimeError) as exc:
            self.note(str(exc))
            return
        self.map_pending = True
        self.note("正在保存二维栅格和三维点云…")
        deadline = time.monotonic() + 120
        timer = C.QTimer(self)

        def check():
            if not future.done() and time.monotonic() < deadline:
                return
            timer.stop()
            timer.deleteLater()
            self.map_pending = False
            if not future.done():
                self.note("保存响应超时，请检查 " + str(out))
                return
            try:
                res = future.result()
                self.note("地图已保存到 " + str(out) if res.success else res.message)
            except Exception as exc:
                self.note(str(exc))

        timer.timeout.connect(check)
        timer.start(100)

    def open_file(self):
        path, _ = W.QFileDialog.getOpenFileName(
            self, "选择目标配置", self.path, "YAML (*.yaml *.yml)"
        )
        if path:
            self.load_file(path)

    def load_file(self, path):
        try:
            data = yaml.safe_load(Path(path).read_text())
            formal = "nav_plan_node" in data
            params = data["nav_plan_node" if formal else "nav_to_pose_client"][
                "ros__parameters"
            ]
            if formal:
                points = [
                    (name, *params["waypoints"][name])
                    for name in ["recovery", "occupy", "attack", "defend"]
                ]
                self.health.setValue(float(params.get("health_threshold", 0.25)))
            else:
                patrol = params["patrol"]
                points = [
                    (name, *patrol["points"][name]) for name in patrol["point_names"]
                ]
                self.loop.setChecked(bool(patrol.get("loop", True)))
                self.wait.setValue(float(patrol.get("wait_seconds", 1.0)))
            mode = "formal" if formal else patrol.get("mode", "test")
            if not formal and mode not in ("test", "manual", "through", "orbit"):
                raise ValueError("不支持的任务类型")
            if mode == "orbit":
                radius = float(patrol["orbit_radius"])
                if len(points) != 1 or not .75 <= radius <= 5.:
                    raise ValueError("圆周巡检需要一个圆心，半径为 0.75 至 5 米")
                self.radius.setValue(radius)
            if not points or any(len(p) != 4 for p in points):
                raise ValueError("目标点必须包含 [x,y,z]")
            if any(
                not isinstance(n, str)
                or not re.fullmatch(r"[A-Za-z0-9_]+", n)
                or not all(math.isfinite(v) for v in xyz)
                for n, *xyz in points
            ) or len(set(p[0] for p in points)) != len(points):
                raise ValueError("点名或坐标无效")
            self.list.clear()
            for point in points:
                self.add_point(values=point)
            self.points()
            self.mode.setCurrentIndex(
                self.mode.findData(mode)
            )
            if mode in ("orbit", "manual"):
                self.list.setCurrentRow(0)
            self.path = str(Path(path).resolve())
            self.changed()
            self.note("已读取文件；尚未应用到机器人")
        except (
            OSError,
            KeyError,
            AttributeError,
            TypeError,
            ValueError,
            yaml.YAMLError,
        ) as exc:
            self.note("读取失败：" + str(exc))

    def save_file(self):
        try:
            points = self.points()
            mode = self.mode.currentData()
            if mode in ("explore", "explore_goal"):
                raise ValueError(
                    "探索任务使用在线目标，自动探索参数位于 exploration.yaml"
                )
            if not points:
                raise ValueError("请添加目标点")
            if mode == "formal":
                data = {
                    "nav_plan_node": {
                        "ros__parameters": {
                            "health_threshold": self.health.value(),
                            "waypoints": {n: [x, y, z] for n, x, y, z in points},
                        }
                    }
                }
            else:
                data = {
                    "nav_to_pose_client": {
                        "ros__parameters": {
                            "goal.frame_id": "map",
                            "patrol": {
                                "loop": self.loop.isChecked(),
                                "wait_seconds": self.wait.value(),
                                "point_names": [p[0] for p in points],
                                "points": {n: [x, y, z] for n, x, y, z in points},
                            },
                        }
                    }
                }
            if mode in ("orbit", "through", "manual"):
                patrol = data["nav_to_pose_client"]["ros__parameters"]["patrol"]
                patrol.update(mode=mode, loop=False, wait_seconds=0.)
                if mode == "orbit":
                    row = self.list.currentRow()
                    if row < 0:
                        raise ValueError("请选择巡检圆心")
                    name, *xyz = points[row]
                    patrol.update(orbit_radius=self.radius.value(), point_names=[name], points={name: xyz})
                if mode == "through" and len(points) < 2:
                    raise ValueError("至少需要一个途经点和一个终点")
            path, _ = W.QFileDialog.getSaveFileName(
                self, "保存目标配置", self.path or "patrol.yaml", "YAML (*.yaml)"
            )
            if path:
                Path(path).write_text(
                    yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
                )
                self.path = path
                self.note("配置已保存到 " + path)
        except (OSError, ValueError) as exc:
            self.note("保存失败：" + str(exc))

    def request(self, client, request, done):
        if self.busy:
            self.note("正在处理上一条请求")
            return
        if not client.service_is_ready():
            self.note("服务未连接，请先启动导航客户端")
            return
        try:
            future = client.call_async(request)
        except Exception as exc:
            self.note(str(exc))
            return
        self.busy = True
        deadline = time.monotonic() + 5

        def poll():
            if future.done():
                timer.stop()
                timer.deleteLater()
                self.busy = False
                try:
                    done(future.result())
                except Exception as exc:
                    self.note("请求失败：" + str(exc))
            elif time.monotonic() > deadline:
                timer.stop()
                timer.deleteLater()
                self.busy = False
                future.cancel()
                self.note("请求超时，请检查连接和当前状态")

        timer = C.QTimer(self)
        timer.timeout.connect(poll)
        timer.start(30)

    def apply_config(self, checked=False, on_applied=None):
        try:
            mode = self.mode.currentData()
            points = [] if mode == "explore" else self.points()
            if not points and mode != "explore":
                raise ValueError("请添加目标点")
            if (
                mode in ("explore", "explore_goal")
                and "frontier_explorer" not in self.node.get_node_names()
            ):
                raise ValueError(
                    "请以 navigation_mode:=explore 启动导航；该选择不会在线更换地图链路"
                )
            if mode == "explore":
                points = []
            if mode == "formal" and {p[0] for p in points} != {
                "recovery",
                "occupy",
                "attack",
                "defend",
            }:
                raise ValueError("正式模式需要 recovery / occupy / attack / defend")
            if mode == "through" and len(points) < 2:
                raise ValueError("至少需要一个途经点和一个终点")
            if mode in ("manual", "explore_goal", "orbit"):
                row = self.list.currentRow()
                if row < 0:
                    raise ValueError("请选中一个手动目标")
                points = [points[row]]
                if (
                    mode == "manual"
                    and self.map_view.value_at(points[0][1], points[0][2]) == -1
                ):
                    raise ValueError("目标尚未观测，请选择“探索到目标”逐段建图前往")
            for name, x, y, z in points:
                try:
                    self.check_xy(x, y, mode)
                except ValueError as exc:
                    raise ValueError(name + " · " + str(exc)) from exc
            if mode == "orbit":
                client = self.configure_orbit
                req = ConfigureOrbit.Request(frame_id="map", orbit_radius=self.radius.value())
            else:
                client = self.configure
                req = ConfigurePatrol.Request(mode=mode, frame_id="map",
                    loop=mode == "test" and self.loop.isChecked(),
                    wait_seconds=0. if mode == "through" else self.wait.value(),
                    health_threshold=self.health.value())
            for name, x, y, z in points:
                p = Goal()
                p.goal_frame_id = "map"
                p.goal_x = x
                p.goal_y = y
                p.goal_z = z
                req.points.append(p)
                req.point_names.append(name)

            def apply_client(_=None):
                if _ is not None and not _.success:
                    self.note(_.message)
                    return
                self.request(client, req, applied)

            revision = self.editor_revision

            def applied(res):
                self.applied = res.success and revision == self.editor_revision
                self.note(
                    res.message
                    if self.applied or not res.success
                    else "配置已应用，但表格随后有修改，请重新点击开始或应用"
                )
                if (
                    self.applied
                    and on_applied is not None
                    and self.pending_stop is None
                ):
                    on_applied()

            if mode == "formal":
                if not self.decision.service_is_ready():
                    raise ValueError(
                        "正式决策未启动，请使用 navigation_mode:=prior patrol_mode:=formal 启动导航"
                    )
                # Pause the shared client before updating the decision source.
                self.request(
                    self.clients["pause"],
                    Trigger.Request(),
                    lambda res: (
                        self.request(self.decision, req, apply_client)
                        if res.success
                        else self.note(res.message)
                    ),
                )
            else:
                apply_client()
        except ValueError as exc:
            self.note(str(exc))

    def control(self, name):
        if name == "start":
            state = self.bus.get("status", 1.5)
            if not state or state.emergency_stop or self.pending_stop is not None:
                self.note("未收到可启动的导航状态")
                return
        if name == "start" and not self.applied:
            self.note("正在应用当前目标并开始导航")
            self.apply_config(on_applied=lambda: self.control("start"))
            return
        self.request(
            self.clients[name], Trigger.Request(), lambda res: self.note(res.message)
        )

    def emergency_stop(self):
        self.editor_revision += 1
        self.pending_stop = True
        self.emergency.publish(Bool(data=True))
        self.note("急停请求已发送，等待导航端确认")
        self.monitor_tick()

    def release_stop(self):
        state = self.bus.get("status", 1.5)
        if not state or not state.emergency_stop:
            return
        revision = self.editor_revision
        if not self.confirm(
            "解除急停", "请确认周边安全。解除后需手动开始任务，是否继续？"
        ):
            return
        state = self.bus.get("status", 1.5)
        if not state or not state.emergency_stop:
            return
        if revision != self.editor_revision:
            return
        self.pending_stop = False
        self.emergency.publish(Bool(data=False))
        self.note("已请求解除急停，等待反馈")

    def closeEvent(self, e):
        W.QApplication.instance().removeEventFilter(self)
        self.timer.stop()
        self.slow.stop()
        e.accept()


def main():
    # Let Qt finish its current event before tearing down ROS entities.
    stopping = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.set())
    W.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    W.QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    app = W.QApplication(sys.argv)
    app.setStyle("Fusion")
    node = Node("nav_client_ui")
    window = NavigationConsole(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def run():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    rect = app.primaryScreen().availableGeometry()
    window.resize(min(1580, rect.width() - 20), min(940, rect.height() - 54))
    window.show()
    quit_timer = C.QTimer()
    quit_timer.timeout.connect(
        lambda: app.quit() if stopping.is_set() or not rclpy.ok() else None
    )
    quit_timer.start(100)
    try:
        app.exec_()
    finally:
        window.close()
        executor.shutdown()
        worker.join(2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
