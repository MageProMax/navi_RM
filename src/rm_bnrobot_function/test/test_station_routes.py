"""Check VECTOR route editing and request serialization without dispatching motion."""
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

from PyQt5.QtWidgets import QApplication, QFileDialog
import rclpy
from rclpy.node import Node

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from nav_client_ui import NavigationConsole


def main():
    app = QApplication([])
    rclpy.init(args=["--ros-args", "-p", "ui_start_empty:=true"])
    node = Node("station_route_test")
    ui = NavigationConsole(node)
    calls = []
    ui.request = lambda client, req, done: calls.append((client, req))
    from nav_msgs.msg import OccupancyGrid
    ui.map_view.message = OccupancyGrid()
    ui.map_view.value_at = lambda x, y: 0
    try:
        assert ui.mode.currentData() == "manual"
        ui.mode.setCurrentIndex(ui.mode.findData("through"))
        ui.add_point(("A", 1., 2., 0.))
        ui.apply_config()
        assert not calls
        ui.add_point(("B", 3., 4., 0.))
        with tempfile.TemporaryDirectory() as tmp:
            for mode in ("through", "orbit"):
                ui.mode.setCurrentIndex(ui.mode.findData(mode))
                ui.list.setCurrentRow(1)
                ui.radius.setValue(1.25)
                path = str(Path(tmp) / (mode + ".yaml"))
                with patch.object(QFileDialog, "getSaveFileName", return_value=(path, "")):
                    ui.save_file()
                ui.radius.setValue(2.)
                ui.load_file(path)
                assert ui.mode.currentData() == mode
                ui.apply_config()
                assert calls, ui.notice.text()
                client, req = calls.pop()
                if mode == "through":
                    assert client is ui.configure and req.mode == mode
                    assert req.point_names == ["A", "B"] and not req.loop and req.wait_seconds == 0.
                else:
                    assert client is ui.configure_orbit and req.orbit_radius == 1.25
                    assert req.point_names == ["B"] and req.points[0].goal_x == 3.
    finally:
        ui.close()
        node.destroy_node()
        rclpy.shutdown()
        app.quit()


if __name__ == "__main__":
    main()
