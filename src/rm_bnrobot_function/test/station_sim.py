"""Exercise installed Qt controls on an isolated dry-run Gazebo replica."""

import sys, os, time, json, math, threading
from pathlib import Path
from PyQt5 import QtWidgets as W, QtCore as C
from PyQt5.QtTest import QTest
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from rm_interfaces.msg import OwnPara
from gazebo_msgs.srv import DeleteEntity
from std_msgs.msg import Bool

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [
    str(ROOT / "install/rm_bnrobot_function/lib/rm_bnrobot_function"),
    str(ROOT / "src/rm_bringup/sim_bringup/test"),
]
from nav_client_ui import NavigationConsole
from center_loop import CenterLoop

if (
    __name__ != "__main__"
    or not __debug__
    or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
    or int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 0
):
    raise RuntimeError(
        "Run directly with assertions enabled in an isolated simulation domain"
    )
root = ROOT / "log/ui_check"
root.mkdir(exist_ok=True, parents=True)
rclpy.init(
    args=["--ros-args", "-p", "use_sim_time:=true", "-p", "ui_start_empty:=true"]
)
app = W.QApplication([])
app.setStyle("Fusion")
node = Node("station_test")
w = NavigationConsole(node)
w.resize(1600, 960)
w.show()
b = w.bus
v = w.map_view
result = {}
loop = CenterLoop(node, result)


def truth(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    loop.record(
        m.header.stamp,
        [p.x, p.y],
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


node.create_subscription(Odometry, "/odom", truth, 10)
hp = node.create_publisher(OwnPara, "/own_para", 10)
ex = SingleThreadedExecutor()
ex.add_node(node)
worker = threading.Thread(target=ex.spin, daemon=True)
worker.start()


def wait(fn, timeout, why):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if not rclpy.ok():
            raise RuntimeError("ROS shutdown during " + why)
        QTest.qWait(25)
        if fn():
            return
    raise RuntimeError((why, w.log.toPlainText()[-450:], b.params, sorted(b.latest)))


def snap(name):
    QTest.qWait(140)
    assert w.grab().save(str(root / (name + ".png")))
    print(
        name,
        w.state_label.text(),
        w.target_label.text(),
        w.strategy.text(),
        w.values["xy"].text(),
    )


def call(cls, name, request):
    c = node.create_client(cls, name)
    wait(c.service_is_ready, 10, name)
    f = c.call_async(request)
    wait(f.done, 15, name)
    return f.result()


def status(key):
    return w.last_status and w.last_status.state == key


def start():
    wait(w.start.isEnabled, 5, "start enabled")
    w.start.click()
    wait(lambda: w.last_status.active, 20, "dispatch")


def run():
    wait(
        lambda: b.params.get("dry_run") is True
        and w.last_status
        and v.message
        and v.robot
        and b.get("scan")
        and b.get("scan2")
        and b.get("can")
        and b.get("odom"),
        75,
        "ROS ready",
    )
    if b.params.get("dry_run") is not True:
        raise RuntimeError("Simulation CAN dry_run required")
    print("Runtime", b.params, sorted(b.latest))
    if w.last_status.emergency_stop and "view" not in sys.argv:
        w.confirm = lambda *_: True
        w.release.click()
        wait(lambda: not w.last_status.emergency_stop, 5, "unlocked")
    QTest.qWait(1100)
    snap("main")
    if "view" in sys.argv:
        for xy in [*loop.ROUTE, (-0.012, -0.206)]:
            w.map_selected(*xy)
        snap("edit")
        w.dim.click()
        w.persp.click()
        QTest.qWait(600)
        snap("cloud")
        w.tab(2)
        snap("diagnostic")
        return
    w.mode.setCurrentIndex(w.mode.findData("manual"))
    w.tools_by_name["add"].click()
    QTest.mouseClick(
        v, C.Qt.LeftButton, pos=v.transform().map(C.QPointF(0.5, -3.0)).toPoint()
    )
    assert len(w.points()) == 1, w.log.toPlainText()
    w.apply.click()
    wait(lambda: status("ready") and w.applied, 6, "apply")
    start()
    QTest.qWait(850)
    snap("manual")
    w.pause.click()
    wait(lambda: status("paused"), 6, "pause")
    snap("pause")
    start()
    QTest.qWait(500)
    w.stop.click()
    wait(lambda: status("stopped"), 6, "stop")
    w.estop.click()
    wait(lambda: w.last_status.emergency_stop and w.pending_stop is None, 6, "estop")
    wait(
        lambda: b.get("can") and bytes(b.get("can").data)[:6] == bytes(6), 3, "CAN zero"
    )
    snap("emergency")
    w.confirm = lambda *_: True
    w.release.click()
    wait(
        lambda: not w.last_status.emergency_stop and w.last_status.paused,
        6,
        "remains paused",
    )
    w.map_selected(-0.012, -0.206)
    start()
    wait(lambda: status("complete"), 30, "home")
    QTest.qWait(500)
    w.list.clear()
    w.mode.setCurrentIndex(w.mode.findData("test"))
    w.wait.setValue(0.2)
    for xy in [*loop.ROUTE, (-0.012, -0.206)]:
        w.map_selected(*xy)
    assert len(w.points()) == 6, w.log.toPlainText()
    snap("edit")
    for x, y in [(1366, 768), (1920, 1080), (2560, 1440), (2560, 1600), (3840, 2160)]:
        w.resize(x, y)
        snap("layout_%s_%s" % (x, y))
    w.resize(1600, 960)
    call(DeleteEntity, "/delete_entity", DeleteEntity.Request(name="center_loop_posts"))
    loop.spawn(call, wait)
    start()
    hp.publish(OwnPara(maximum_hp=400, current_hp=400))
    QTest.qWait(1800)
    snap("navigation")
    w.tab(2)
    snap("diagnostic")
    w.tab(1)
    snap("layers")
    w.tab(0)
    w.dim.click()
    w.persp.click()
    QTest.qWait(600)
    snap("cloud")
    print("clouds", [(k, len(c[1])) for k, c in v.clouds.items()])
    w.dim.click()
    wait(
        lambda: w.last_status
        and w.last_status.point_index == 1
        and w.last_status.active,
        60,
        "central aisle",
    )
    QTest.qWait(1100)
    snap("avoidance")
    wait(
        lambda: w.last_status
        and w.last_status.point_index == 3
        and w.last_status.active,
        60,
        "north",
    )
    QTest.qWait(800)
    snap("north")
    wait(lambda: status("complete") and w.last_status.point_index >= 6, 100, "complete")
    QTest.qWait(600)
    loop.finish()
    snap("home")
    (root / "result.json").write_text(json.dumps(result))
    w.mode.setCurrentIndex(w.mode.findData("manual"))
    w.list.setCurrentRow(0)
    start()
    QTest.qWait(4200)
    hp.publish(OwnPara(maximum_hp=400, current_hp=399))
    wait(lambda: b.data("spin"), 10, "spin")
    snap("spin")
    w.estop.click()
    wait(
        lambda: w.last_status.emergency_stop and not b.data("spin"), 6, "spin emergency"
    )
    print("PASS")


try:
    run()
finally:
    w.close()
    ex.shutdown()
    worker.join(2)
    node.destroy_node()
    rclpy.try_shutdown()
