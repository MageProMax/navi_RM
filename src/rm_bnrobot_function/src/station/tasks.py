import math, re, time
from .widgets import *
from interface.srv import Relocalize


class Tasks:
    def note(self, s):
        self.log.appendPlainText(time.strftime("%H:%M:%S") + "  " + s)
        self.notice.setText(
            self.notice.fontMetrics().elidedText(
                s, Qt.ElideRight, max(180, self.notice.width())
            )
        )
        self.notice.setToolTip(s)

    def points(self):
        return [self.list.item(i).data(Qt.UserRole) for i in range(self.list.count())]

    def selection(self, index):
        self.map_view.current = index
        self.map_view.update()
        for b in self.edits:
            b.setEnabled(index >= 0)
        if self.mode.currentData() in ("manual", "explore_goal", "orbit"):
            self.changed()

    def select_point(self, i):
        if i < self.list.count():
            self.list.setCurrentRow(i)

    def changed(self, *_):
        self.editor_revision += 1
        self.applied = False
        mode = self.mode.currentData()
        n = self.list.count()
        self.count.setText(f"{n:02}")
        self.empty.setVisible(not n)
        self.badge.setCurrentIndex(int(n > 0))
        self.radius.setVisible(mode == "orbit")
        self.cycle.setVisible(mode == "test")
        self.blood.setVisible(mode == "formal")
        self.explore_label.setVisible(mode in ("explore", "explore_goal"))
        self.scope.setText(
            {
                "through": "按顺序连续通过，最后一点为终点",
                "orbit": "以选中的目标为圆心持续巡检",
                "test": "按序执行全部目标，选中仅用于编辑",
                "manual": "只执行选中的目标点",
                "formal": "由决策节点选择补给、占领等目标",
                "explore": "由探索器选择前沿，任务列表不参与",
                "explore_goal": "逐段探索至当前选中的目的地",
            }[mode]
        )
        self.map_view.show_points(
            [] if mode == "explore" else self.points(), mode in ("test", "through")
        )
        self.progress_text.setText("本地草稿")
        self.progress.setValue(0)
        self.add.setEnabled(mode != "explore")
        self.list.setEnabled(mode != "explore")
        for b in self.edits:
            b.setEnabled(mode != "explore" and self.list.currentRow() >= 0)
        self.map_view.completed = 0
        for i in range(n):
            self.list.item(i).setData(Qt.UserRole + 1, None)

    def add_point(self, values):
        item = W.QListWidgetItem()
        item.setData(Qt.UserRole, tuple(values))
        self.list.addItem(item)
        self.list.setCurrentItem(item)
        self.changed()

    def name(self):
        taken = {v[0] for v in self.points()}
        i = 1
        while f"P{i:02}" in taken:
            i += 1
        return f"P{i:02}"

    def remove(self):
        if self.list.currentRow() >= 0:
            self.list.takeItem(self.list.currentRow())
            self.changed()

    def reorder(self, delta):
        i = self.list.currentRow()
        j = i + delta
        if i < 0 or not 0 <= j < self.list.count():
            return
        self.list.insertItem(j, self.list.takeItem(i))
        self.list.setCurrentRow(j)
        self.changed()

    def confirm(self, title, body):
        return (
            W.QMessageBox.question(
                self,
                title,
                body,
                W.QMessageBox.Yes | W.QMessageBox.No,
                W.QMessageBox.No,
            )
            == W.QMessageBox.Yes
        )

    def clear_points(self):
        if self.confirm("清空目标", "仅清空本地草稿，正在运行的任务将继续。"):
            self.list.clear()
            self.changed()

    def edit(self, index):
        values = self.points()[index] if index >= 0 else (self.name(), 0.0, 0.0, 0.0)
        d = W.QDialog(self)
        d.setWindowTitle("编辑目标点" if index >= 0 else "添加目标点")
        d.setMinimumWidth(330)
        l = box(d, m=18)
        name = W.QLineEdit(values[0])
        row(l, label("点名"), name)
        inputs = [spin(-1e5, 1e5, v, 3) for v in values[1:]]
        for key, w in zip("XYZ", inputs):
            row(l, label(key + " / m"), w)
        error = label("", RED, 12)
        l.addWidget(error)
        buttons = W.QDialogButtonBox(W.QDialogButtonBox.Ok | W.QDialogButtonBox.Cancel)
        l.addWidget(buttons)

        def accept():
            n = name.text().strip()
            if not re.fullmatch(r"[A-Za-z0-9_]+", n) or any(
                v[0] == n and i != index for i, v in enumerate(self.points())
            ):
                error.setText("点名须唯一，仅使用字母、数字和下划线")
                return
            v = (n, *(i.value() for i in inputs))
            if index < 0:
                self.add_point(v)
            else:
                self.list.item(index).setData(Qt.UserRole, v)
                self.changed()
            self.map_view.focus(*v[1:3])
            d.accept()

        buttons.accepted.connect(accept)
        buttons.rejected.connect(d.reject)
        d.exec_()

    def check_xy(self, x, y, mode):
        cell = self.map_view.value_at(x, y)
        if self.map_view.message is None:
            raise ValueError("请等待地图加载")
        if cell is None and mode != "explore_goal":
            raise ValueError("目标超出地图")
        if cell == -1 and mode != "explore_goal":
            raise ValueError("目标尚未观测，请改用探索到目标")
        if cell is not None and cell >= 65:
            raise ValueError("该位置为障碍物，请选择空闲区域")

    def shift_point(self, i, x, y):
        if i >= self.list.count() or self.mode.currentData() == "explore":
            return
        try:
            self.check_xy(x, y, self.mode.currentData())
        except ValueError as e:
            self.note(str(e))
            return
        old = self.points()[i]
        self.list.item(i).setData(
            Qt.UserRole, (old[0], round(x, 3), round(y, 3), old[3])
        )
        self.list.setCurrentRow(i)
        self.changed()

    def map_selected(self, x, y):
        mode = self.mode.currentData()
        if self.exploring and mode in ("explore", "manual", "explore_goal"):
            if self.map_view.value_at(x, y) in (-1, None):
                mode = "explore_goal"
            elif mode == "explore":
                mode = "manual"
            self.mode.setCurrentIndex(self.mode.findData(mode))
        try:
            self.check_xy(x, y, mode)
        except ValueError as e:
            self.note(str(e))
            return
        if mode in ("manual", "explore_goal", "formal") and self.list.currentRow() >= 0:
            self.shift_point(self.list.currentRow(), x, y)
        else:
            self.add_point((self.name(), round(x, 3), round(y, 3), 0.0))
        self.note(f"已标点  ({x:.2f}, {y:.2f}) m · 尚未下发")

    def relocate(self, x, y, a):
        s = self.bus.get("status")
        path = self.bus.params.get("map_path")
        if (
            not s
            or s.active
            or not (s.paused or s.state in ("complete", "stopped", "ready"))
            or not path
        ):
            self.note("重定位需要先暂停任务并连接先验地图定位器")
            return
        if not self.confirm(
            "GICP 重定位",
            f"设置位置 ({x:.2f}, {y:.2f}) m，朝向 {math.degrees(a):.1f}°？",
        ):
            return
        s = self.bus.get("status")
        if (
            not s
            or s.active
            or not (s.paused or s.state in ("complete", "stopped", "ready"))
        ):
            return
        self.request(
            self.reloc,
            Relocalize.Request(pcd_path=path, x=x, y=y, yaw=a),
            lambda r: self.note(r.message),
        )
        self.tools_by_name["pan"].click()
