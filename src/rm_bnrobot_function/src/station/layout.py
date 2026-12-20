from .morning import Pilot, Sky
from .widgets import *
from .canvas import Canvas, LAYERS


class Layout:
    def build_ui(self):
        self.setWindowTitle("VECTOR   /   机器人导航工作站")
        self.setStyleSheet(STYLE)
        self.resize(1560, 920)
        root = W.QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = box(root, g=0)
        bar = Sky()
        bar.setObjectName("header")
        bar.setFixedHeight(62)
        outer.addWidget(bar)
        top = box(bar, True, 12, 12)
        logo = W.QLabel()
        logo.setPixmap(icon("logo", BLUE).pixmap(32, 32))
        self.env = label()
        self.strategy = label()
        self.connected = label()
        self.clock_label = label("", MUTED, 14, False, True)
        for w in (
            logo,
            label("VECTOR", FG, 21, True, True),
            label("导航工作站", MUTED, 15),
            self.env,
            label("在线探索" if self.exploring else "先验地图", MUTED, 13),
            self.strategy,
        ):
            top.addWidget(w)
        top.addStretch()
        top.addWidget(self.connected)
        top.addWidget(self.clock_label)
        self.left_btn = button(
            "",
            lambda: self.left.setVisible(self.left_btn.isChecked()),
            "left",
            "任务面板  [Ctrl+1]",
            34,
            True,
        )
        self.right_btn = button(
            "",
            lambda: self.right.setVisible(self.right_btn.isChecked()),
            "right",
            "状态面板  [Ctrl+2]",
            34,
            True,
        )
        for b in [self.left_btn, self.right_btn]:
            b.setChecked(True)
            top.addWidget(b)
        self.full = button("", self.immersive, "fit", "沉浸显示  [F11]", 34, True)
        top.addWidget(self.full)
        self.split = W.QSplitter()
        self.split.setHandleWidth(2)
        self.split.setChildrenCollapsible(False)
        outer.addWidget(self.split, 1)
        self.left = W.QFrame()
        self.right = W.QFrame()
        self.map_view = Canvas(self.bus)
        for w in (self.left, self.map_view, self.right):
            self.split.addWidget(w)
        for w in (self.left, self.right):
            w.setObjectName("panel")
            w.setMinimumWidth(252)
            w.setMaximumWidth(460)
        self.split.setStretchFactor(1, 1)
        self.split.setSizes([286, 980, 290])
        self.tasks()
        self.tools()
        self.monitor()
        self.log = W.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(300)
        self.log.setFixedHeight(105)
        self.log.hide()
        outer.addWidget(self.log)
        foot = W.QFrame()
        foot.setObjectName("panel")
        outer.addWidget(foot)
        foot.setFixedHeight(62)
        bottom = box(foot, True, 10, 14)
        self.state_label = label("状态未知", FG, 15, True)
        self.target_label = label("—", MUTED, 13)
        self.elapsed = label("", FG, 13, False, True)
        for w in (self.state_label, self.target_label, self.elapsed):
            bottom.addWidget(w)
        bottom.addWidget(
            button(
                "",
                lambda: self.log.setVisible(not self.log.isVisible()),
                "log",
                "事件记录  [L]",
                34,
            )
        )
        self.notice = label("", MUTED, 13)
        self.notice.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Preferred)
        bottom.addWidget(self.notice, 1)
        self.lock = label()
        bottom.addWidget(self.lock)
        self.release = button("解除急停", self.release_stop, width=88)
        bottom.addWidget(self.release)
        self.estop = button(
            "紧急停止",
            self.emergency_stop,
            "alert",
            "请求停止平移和自旋  [F12]",
            130,
            kind="danger",
        )
        self.estop.setFixedHeight(40)
        bottom.addWidget(self.estop)
        W.QApplication.instance().installEventFilter(self)
        for key, callback in [
            ("Ctrl+1", self.left_btn.click),
            ("Ctrl+2", self.right_btn.click),
            ("F11", self.full.click),
            ("Shift+F", self.map_view.full_extent),
            ("L", lambda: self.log.setVisible(not self.log.isVisible())),
            ("F", self.map_view.fit_map),
            ("M", self.tools_by_name["measure"].click),
            ("A", self.tools_by_name["add"].click),
            ("Esc", self.tools_by_name["pan"].click),
            ("Ctrl+O", self.open_file),
            ("Ctrl+S", self.save_file),
        ]:
            W.QShortcut(G.QKeySequence(key), self, activated=callback)

    def immersive(self, checked):
        if checked:
            self.show_before = (
                self.left_btn.isChecked(),
                self.right_btn.isChecked(),
                self.isMaximized(),
            )
            self.showFullScreen()
        else:
            self.showMaximized() if self.show_before[2] else self.showNormal()
        for i, (w, b) in enumerate(
            ((self.left, self.left_btn), (self.right, self.right_btn))
        ):
            show = not checked and self.show_before[i]
            w.setVisible(show)
            b.setChecked(show)

    def tasks(self):
        l = box(self.left, m=14, g=9)
        self.badge = W.QStackedWidget()
        self.badge.setFixedSize(46, 46)
        star = label("✦", "#dc609e", 30, True)
        star.setAlignment(Qt.AlignCenter)
        self.badge.addWidget(star)
        self.badge.addWidget(Pilot(46))
        row(
            l,
            self.badge,
            label("导航任务", FG, 17, True),
            None,
            button("", self.open_file, "open", "载入任务  Ctrl+O", 34),
            button("", self.save_file, "save", "保存任务  Ctrl+S", 34),
        )
        self.mode = W.QComboBox()
        for t, k in [
            ("多点巡航", "test"),
            ("单点导航", "manual"),
            ("连续途经点", "through"),
            ("圆周巡检", "orbit"),
            ("正式决策", "formal"),
            ("自动探索", "explore"),
            ("探索到目标", "explore_goal"),
        ]:
            self.mode.addItem(t, k)
        self.mode.setFixedHeight(38)
        l.addWidget(self.mode)
        self.scope = label("", MUTED, 12)
        self.scope.setWordWrap(True)
        l.addWidget(self.scope)
        self.radius = W.QDoubleSpinBox()
        self.radius.setRange(.75, 5.)
        self.radius.setSingleStep(.05)
        self.radius.setValue(1.)
        self.radius.setPrefix("巡检半径 ")
        self.radius.setSuffix(" m")
        l.addWidget(self.radius)
        line(l)
        self.count = label("", BLUE, 13, True, True)
        self.add = button("添加", lambda: self.edit(-1), "plus", "输入精确位置", 72)
        row(l, label("目标序列", FG, 14, True), self.count, None, self.add)
        self.list = W.QListWidget()
        self.list.setItemDelegate(Waypoint(self.list))
        self.list.setVerticalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        self.list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.list.setMinimumHeight(52)
        l.addWidget(self.list, 1)
        self.empty = W.QWidget(self.list.viewport())
        empty_box = box(self.empty, g=5)
        empty_box.addStretch()
        self.guide = Pilot(104)
        empty_box.addWidget(self.guide, 0, Qt.AlignCenter)
        hint = label("点击地图标点工具\n或双击地图添加目标", MUTED, 13)
        hint.setAlignment(Qt.AlignCenter)
        empty_box.addWidget(hint)
        empty_box.addStretch()
        self.empty.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.empty.setGeometry(self.list.viewport().rect())
        self.edits = [
            button("", fn, k, t, 38)
            for k, t, fn in [
                ("up", "上移", lambda: self.reorder(-1)),
                ("down", "下移", lambda: self.reorder(1)),
                ("edit", "编辑", lambda: self.edit(self.list.currentRow())),
                ("del", "删除", self.remove),
                ("undo", "清空列表", self.clear_points),
            ]
        ]
        row(l, *self.edits)
        self.loop = W.QCheckBox("循环")
        self.wait = spin(0, 3600, 1, 1)
        self.wait.setSuffix(" s")
        self.health = spin(0.01, 1, 0.25)
        self.cycle = W.QWidget()
        row(box(self.cycle), self.loop, None, label("停留", MUTED, 13), self.wait)
        self.blood = W.QWidget()
        row(box(self.blood), label("补给血量阈值", MUTED), None, self.health)
        l.addWidget(self.cycle)
        l.addWidget(self.blood)
        self.explore_label = label("", AMBER, 12)
        self.explore_label.setWordWrap(True)
        l.addWidget(self.explore_label)
        line(l)
        self.progress = W.QProgressBar()
        self.progress.setTextVisible(False)
        self.progress.setRange(0, 100)
        self.progress.setValue(0)
        self.progress_text = label("尚未下发", MUTED, 13)
        self.apply = button(
            "应用配置", self.apply_config, "check", "仅应用配置，当前任务会暂停"
        )
        row(l, self.progress_text, None, self.apply)
        l.addWidget(self.progress)
        self.start = button(
            "开始导航", lambda: self.control("start"), "play", kind="primary"
        )
        self.start.setFixedHeight(42)
        l.addWidget(self.start)
        self.pause = button("暂停", lambda: self.control("pause"), "pause")
        self.stop = button("取消任务", lambda: self.control("stop"), "stop")
        row(l, self.pause, self.stop)
        self.list.currentRowChanged.connect(self.selection)
        self.list.itemDoubleClicked.connect(lambda _: self.edit(self.list.currentRow()))
        self.list.itemClicked.connect(
            lambda item: self.map_view.focus(*item.data(Qt.UserRole)[1:3])
        )
        for sig in [
            self.mode.currentIndexChanged,
            self.loop.toggled,
            self.wait.valueChanged,
            self.radius.valueChanged,
            self.health.valueChanged,
        ]:
            sig.connect(self.changed)

    def eventFilter(self, obj, event):
        if event.type() == C.QEvent.KeyPress and event.key() == Qt.Key_F12:
            if not event.isAutoRepeat():
                self.emergency_stop()
            return True
        if (
            event.type() == C.QEvent.Resize
            and hasattr(self, "empty")
            and obj == self.list.viewport()
        ):
            self.guide.setVisible(obj.height() > 165)
            self.empty.setGeometry(obj.rect())
        return super().eventFilter(obj, event)

    def tools(self):
        v = self.map_view
        overlay = box(v, m=16, g=6)

        def rack(vertical=False):
            frame = W.QFrame()
            frame.setObjectName("group")
            frame.setSizePolicy(W.QSizePolicy.Fixed, W.QSizePolicy.Fixed)
            return frame, box(frame, not vertical, 4, 3)

        group, tools = rack()
        self.tools_by_name = {}
        g = W.QButtonGroup(self)
        for name, key, tip in [
            ("pan", "pan", "平移 · 右键拖动旋转  [Esc]"),
            ("add", "add", "连续标点  [A]"),
            ("measure", "measure", "距离测量  [M]"),
            ("initial", "logo", "拖动设置初始位姿 · GICP 重定位"),
        ]:
            b = button("", lambda _, n=name: v.set_tool(n), key, tip, 35, True)
            self.tools_by_name[name] = b
            g.addButton(b)
            tools.addWidget(b)
        self.tools_by_name["pan"].click()
        views, vl = rack()
        self.dim = button("3D", self.switch_dim, "cube", "切换二维 / 三维", 61, True)
        vl.addWidget(self.dim)
        self.persp = button(
            "透视",
            lambda x: setattr(v, "perspective", x),
            tip="关闭时使用正交投影",
            width=46,
            check=True,
        )
        vl.addWidget(self.persp)
        self.persp.hide()
        vl.addWidget(button("", lambda: self.tab(1), "layers", "图层管理", 34))
        row(overlay, group, None, views)
        overlay.addStretch()
        zoom, zl = rack(True)
        zl.addWidget(button("", lambda: v.zoom(1.4), "plus", "放大", 35))
        zl.addWidget(button("", lambda: v.zoom(1 / 1.4), "minus", "缩小", 35))
        zl.addWidget(
            button("", v.fit_map, "fit", "工作区复位 F · 完整地图 Shift+F", 35)
        )
        self.follow = button("", v.set_follow, "focus", "跟随机器人", 35, True)
        zl.addWidget(self.follow)
        v.followChanged.connect(self.follow.setChecked)
        row(overlay, None, zoom)
        overlay.addSpacing(38)
        v.picked.connect(self.map_selected)
        v.shifted.connect(self.shift_point)
        v.selected.connect(self.select_point)
        v.initial.connect(self.relocate)
        v.notice.connect(self.note)

    def switch_dim(self, on):
        self.timer.setInterval(27 if on else 16)
        self.map_view.tilt = 0.72 if on else 0.0
        self.persp.setVisible(on)
        for key in ("world", "primary", "secondary"):
            self.layers[key].setChecked(on)
        self.map_view.update()

    def tab(self, n):
        self.right.setVisible(True)
        self.right_btn.setChecked(True)
        self.pages.setCurrentIndex(n)
        self.tabs[n].setChecked(True)

    def monitor(self):
        self.values = {}
        l = box(self.right, g=0)
        tabs = W.QWidget()
        tl = box(tabs, True, 10, 4)
        l.addWidget(tabs)
        group = W.QButtonGroup(self)
        self.tabs = []
        for i, t in enumerate(["状态", "图层", "诊断"]):
            b = button(t, lambda _, n=i: self.tab(n), check=True)
            group.addButton(b)
            tl.addWidget(b)
            self.tabs.append(b)
        self.tabs[0].setChecked(True)
        line(l)
        self.pages = W.QStackedWidget()
        l.addWidget(self.pages)

        def page():
            s = W.QScrollArea()
            s.setWidgetResizable(True)
            s.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            w = W.QWidget()
            s.setWidget(w)
            self.pages.addWidget(s)
            return box(w, m=14, g=9)

        def fields(layout, specs):
            for key, title in specs:
                value = self.values[key] = label("—", FG, 13)
                value.setTextInteractionFlags(Qt.TextSelectableByMouse)
                row(layout, label(title, MUTED, 13), None, value)

        def heading(layout, title):
            line(layout)
            row(layout, label("✦", "#ce548d", 16), label(title, FG, 14, True), None)

        l = page()
        row(
            l,
            label("底盘合速度", FG, 15, True),
            None,
            label("ODOM   /   10 s", MUTED, 11, False, True),
        )
        self.meter = Instrument()
        l.addWidget(self.meter)
        fields(l, [("velocity", "Vx / Vy"), ("omega", "角速度"), ("spin", "受击自旋")])
        heading(l, "实时位姿   /   MAP")
        fields(
            l,
            [
                ("xy", "X / Y"),
                ("height", "Z / 朝向"),
                ("direction", "移动方向"),
                ("loc", "定位状态"),
            ],
        )
        heading(l, "激光雷达   /   MID-360")
        for key, title, color in [
            ("scan", "主雷达", "#006987"),
            ("scan2", "副雷达", "#ad4708"),
        ]:
            b = W.QCheckBox(title)
            b.setChecked(True)
            b.setStyleSheet("color:" + color + ";")
            setattr(self, key + "_toggle", b)
            self.values[key] = label("—")
            row(l, b, None, self.values[key])
        heading(l, "路径图例")
        for title, clr in [
            ("全局规划路径", BLUE),
            ("历史轨迹", "#bb3288"),
            ("任务顺序 · 虚线", MUTED),
            ("移动方向 / 局部路径", GREEN),
        ]:
            row(
                l,
                label("┄┄" if "虚线" in title else "━━", clr, 15, True),
                label(title, MUTED, 13),
                None,
            )
        l.addStretch()
        l = page()
        self.layers = {}
        for k, title, enabled in LAYERS:
            if k in ("map", "plan", "scan", "primary"):
                l.addWidget(
                    label(
                        {
                            "map": "环境地图",
                            "plan": "导航与运动",
                            "scan": "实时感知",
                            "primary": "点云与几何",
                        }[k],
                        BLUE,
                        14,
                        True,
                    )
                )
            b = self.layers[k] = W.QCheckBox(title)
            b.setChecked(bool(enabled))
            b.toggled.connect(lambda on, key=k: self.map_view.layers.update({key: on}))
            l.addWidget(b)
            if k in ("scan", "scan2"):
                other = getattr(self, k + "_toggle")
                other.toggled.connect(b.setChecked)
                b.toggled.connect(other.setChecked)
        heading(l, "显示高度   /   MAP · m")
        self.lo = spin(-100, 100, -5, 1)
        self.hi = spin(-100, 100, 8, 1)
        row(l, self.lo, label("至", MUTED), self.hi)
        for s in [self.lo, self.hi]:
            s.valueChanged.connect(
                lambda: setattr(
                    self.map_view,
                    "filter",
                    tuple(sorted([self.lo.value(), self.hi.value()])),
                )
            )
        l.addWidget(button("清除历史轨迹", lambda: self.map_view.trail.clear(), "del"))
        l.addWidget(label("MPPI 候选轨迹未配置发布\n高度筛选仅改变本地显示", MUTED, 12))
        l.addStretch()
        l = page()
        l.addWidget(label("定位与链路", FG, 15, True))
        fields(
            l,
            [
                ("lio", "FAST-LIO"),
                ("gicp", "GICP"),
                ("inlier", "内点比例"),
                ("fitness", "配准误差 m²"),
                ("tf", "地图变换"),
                ("map", "地图尺寸"),
                ("grid", "地图分辨率"),
                ("plan", "全局路径"),
                ("mapping", "在线建图"),
            ],
        )
        if self.exploring:
            fields(l, [("keyframes", "关键帧 / 回环"), ("frontiers", "候选前沿组")])
            self.save_map = button("保存地图快照", self.export_map, "save")
            l.addWidget(self.save_map)
        for k, title in [("scan", "主雷达"), ("scan2", "副雷达")]:
            heading(l, title)
            fields(
                l,
                [
                    (k + "freq", "扫描频率"),
                    (k + "delay", "扫描时间差"),
                    (k + "last", "接收间隔"),
                    (k + "cloud", "点云 / 帧"),
                    (k + "tf", "安装变换"),
                ],
            )
        heading(l, "底盘与运动")
        fields(
            l,
            [
                ("can", "CAN 指令帧"),
                ("command", "指令速度"),
                ("effective", "仲裁输出"),
                ("permission", "自旋许可"),
                ("hp", "血量"),
                ("avoidance", "恢复行为"),
                ("estop", "导航急停反馈"),
            ],
        )
        self.diagnostics = label("", MUTED, 12)
        self.diagnostics.setWordWrap(True)
        l.addWidget(self.diagnostics)
        l.addWidget(button("查看事件记录", lambda: self.log.show(), "log"))
        l.addStretch()
