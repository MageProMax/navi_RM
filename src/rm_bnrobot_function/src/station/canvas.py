"""Map in metres, Y up. Layers share the same invertible ground projection."""

import math
import xml.etree.ElementTree as ET
from collections import deque
import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from .telemetry import yaw, cloud_xyz, seconds

Qt = C.Qt
P = C.QPointF
Color = G.QColor
LAYERS = [
    ("map", "先验 / SLAM 栅格", 1),
    ("global", "全局代价", 0),
    ("local", "局部代价", 1),
    ("plan", "全局路径", 1),
    ("localplan", "局部路径 · 有源时", 1),
    ("route", "任务顺序", 1),
    ("trail", "行驶轨迹", 1),
    ("footprint", "运动包络", 1),
    ("scan", "主雷达扫描", 1),
    ("scan2", "副雷达扫描", 1),
    ("primary", "主雷达导航点云", 0),
    ("secondary", "副雷达原始点云", 0),
    ("world", "三维先验点云", 0),
    ("clear", "主雷达清除点", 0),
    ("clear2", "副雷达清除点", 0),
    ("mount", "安装位置与量程", 0),
    ("grid", "坐标网格", 1),
]
COLORS = {
    "scan": "#007995",
    "scan2": "#c1470e",
    "primary": "#0084ae",
    "secondary": "#d34b24",
    "clear": "#00825e",
    "clear2": "#b87500",
}


def _costmap_palette():
    """RViz Humble costmap colors with the 0.7 opacity from nav_final.rviz."""
    alpha = int(255 * 0.7 + 0.5) << 24
    lut = np.zeros(256, dtype=np.uint32)
    red = np.arange(1, 99, dtype=np.uint32) * 255 // 100
    lut[1:99] = alpha | (red << 16) | (255 - red)
    lut[99] = alpha | 0x00FFFF  # Inscribed
    lut[100] = alpha | 0xFF00FF  # Lethal
    lut[255] = alpha | 0x708986  # Unknown (-1)
    # RViz diagnostics for out-of-range positive and negative values.
    lut[101:128] = alpha | 0x00FF00
    green = np.arange(127, dtype=np.uint32) * 255 // 126
    lut[128:255] = alpha | 0xFF0000 | (green << 8)
    return lut


COSTMAP_PALETTE = _costmap_palette()


def grid_image(msg, cost=False):
    i = msg.info
    a = np.frombuffer(msg.data, np.int8).reshape(i.height, i.width)
    if cost:
        pixels = COSTMAP_PALETTE[a.view(np.uint8)]
    else:
        pixels = np.zeros((i.height, i.width), np.uint32)
        pixels[a >= 0] = 0xFFF5FAFF
        pixels[a >= 35] = 0xFFB7C1EA
        pixels[a >= 65] = 0xFF69709E
        edge = np.zeros_like(a, dtype=bool)
        for axis in (0, 1):
            for d in (-1, 1):
                edge |= np.roll(a, d, axis) < 65
        pixels[edge & (a >= 65)] = 0xFF464B83
    return G.QImage(
        pixels.data, i.width, i.height, i.width * 4, G.QImage.Format_ARGB32
    ).copy()


def origin(msg):
    o = msg.info.origin
    return o.position.x, o.position.y, yaw(o.orientation)


class Canvas(W.QWidget):
    picked = C.pyqtSignal(float, float)
    shifted = C.pyqtSignal(int, float, float)
    selected = C.pyqtSignal(int)
    initial = C.pyqtSignal(float, float, float)
    notice = C.pyqtSignal(str)
    followChanged = C.pyqtSignal(bool)

    def __init__(self, bus):
        super().__init__()
        self.bus = bus
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)
        self.layers = {k: bool(v) for k, _, v in LAYERS}
        self.center = P()
        self.scale = 40.0
        self.rotation = 0.0
        self.tilt = 0.0
        self.perspective = False
        self.tool = "pan"
        self.follow = False
        self.auto = True
        self.message = None
        self.points = []
        self.current = -1
        self.connect = True
        self.active = None
        self.completed = 0
        self.robot = None
        self.vel = (0.0, 0.0)
        self.trail = deque(maxlen=6000)
        self.drag = None
        self.cursor_xy = None
        self.ruler = []
        self.images = {}
        self.clouds = {}
        self.filter = (-5.0, 8.0)
        self.bounds = None
        self.description = None
        self.box_size = (0.633, 0.526, 0.21)
        self.top_z = 0.265
        self.sensor_offsets = {1: (0.0, 0.22157, 0.33018), -1: (0.0, -0.22157, 0.33018)}
        self.raster = {}
        self.anim = C.QVariantAnimation(self)
        self.anim.setDuration(220)
        self.anim.setEasingCurve(C.QEasingCurve.OutCubic)
        self.anim.valueChanged.connect(self.navigate_to)
        self.setMinimumSize(350, 340)
        self.setAttribute(Qt.WA_OpaquePaintEvent)

    def show_points(self, points, connect=True):
        self.points = points
        self.connect = connect
        self.update()

    def show_map(self, msg):
        if (
            not msg.info.width
            or not msg.info.height
            or msg.info.resolution <= 0
            or msg.header.frame_id != "map"
        ):
            return
        self.message = msg
        self.images["map"] = (msg, grid_image(msg))
        i = msg.info
        a = np.frombuffer(msg.data, np.int8).reshape(i.height, i.width)
        # Exclude isolated ray endpoints from the initial view. Full extent is always available.
        r, c = np.nonzero(a >= 65)
        if len(c) > 100:
            x0, x1 = np.percentile(c, [5, 95])
            y0, y1 = np.percentile(r, [5, 95])
        else:
            x0, y0, x1, y1 = 0, 0, i.width, i.height
        ox, oy, ang = origin(msg)
        s = i.resolution
        cs = math.cos(ang)
        sn = math.sin(ang)
        self.full_bounds = [
            P(ox + s * (cs * x - sn * y), oy + s * (sn * x + cs * y))
            for x in (0, i.width)
            for y in (0, i.height)
        ]
        self.bounds = [
            P(ox + s * (cs * x - sn * y), oy + s * (sn * x + cs * y))
            for x in (x0, x1)
            for y in (y0, y1)
        ]
        if self.auto:
            self.fit_map()

    def value_at(self, x, y):
        if self.message is None:
            return None
        i = self.message.info
        ox, oy, a = origin(self.message)
        dx = x - ox
        dy = y - oy
        col = math.floor((dx * math.cos(a) + dy * math.sin(a)) / i.resolution)
        row = math.floor((dy * math.cos(a) - dx * math.sin(a)) / i.resolution)
        if 0 <= row < i.height and 0 <= col < i.width:
            return self.message.data[row * i.width + col]
        return None

    def fit_map(self):
        self.anim.stop()
        self.set_follow(False)
        self.auto = True
        self.rotation = 0.0
        if not self.bounds:
            return
        rect = G.QPolygonF(self.bounds).boundingRect()
        self.center = rect.center()
        self.scale = max(
            0.1,
            min(
                (self.width() - 78) / max(1.0, rect.width() + 1.0),
                (self.height() - 158) / max(1.0, rect.height() + 1.0),
            ),
        )
        self.update()

    def full_extent(self):
        if not self.bounds:
            return
        original = self.bounds
        self.bounds = self.full_bounds
        self.fit_map()
        self.auto = False
        self.bounds = original

    def resizeEvent(self, e):
        if self.auto:
            self.fit_map()

    def set_follow(self, v):
        self.anim.stop()
        self.follow = v
        if v:
            self.auto = False
        self.followChanged.emit(v)
        self.update()

    def focus(self, x, y):
        self.auto = False
        self.set_follow(False)
        self.anim.stop()
        self.anim.setStartValue(self.center)
        self.anim.setEndValue(P(x, y))
        self.anim.start()

    def navigate_to(self, point):
        self.center = point
        self.update()

    def transform(self):
        a = self.rotation
        cs, sn = math.cos(a), math.sin(a)
        sc = self.scale
        ct = math.cos(self.tilt)
        k = 0.46 * sc / max(self.height(), 1) if self.perspective and self.tilt else 0.0
        tr = G.QTransform()
        tr.translate(-self.center.x(), -self.center.y())
        tr = tr * G.QTransform(
            sc * cs,
            -sc * sn * ct,
            k * sn,
            -sc * sn,
            -sc * cs * ct,
            k * cs,
            0.0,
            0.0,
            1.0,
        )
        return tr * G.QTransform.fromTranslate(self.width() / 2, self.height() / 2 + 6)

    def at(self, pos):
        return self.transform().inverted()[0].map(P(pos))

    def zoom(self, factor, where=None):
        self.anim.stop()
        where = where or self.rect().center()
        before = self.at(where)
        self.auto = False
        self.scale = max(0.08, min(850.0, self.scale * factor))
        if not self.follow:
            self.center += before - self.at(where)
        self.update()

    def wheelEvent(self, e):
        self.zoom(1.18 ** (e.angleDelta().y() / 120), e.pos())

    def set_tool(self, mode):
        self.tool = mode
        self.drag = None
        self.ruler = []
        self.setCursor(Qt.OpenHandCursor if mode == "pan" else Qt.CrossCursor)
        self.update()

    def mousePressEvent(self, e):
        pos = e.pos()
        p = self.at(pos)
        kind = self.tool
        index = -1
        if e.button() == Qt.RightButton:
            kind = "rotate"
        elif e.button() == Qt.MiddleButton:
            kind = "pan"
        elif kind in ("pan", "add"):
            for i, (_, x, y, z) in reversed(list(enumerate(self.points))):
                if (
                    self.transform().map(P(x, y))
                    + P(29 * sum(q[1:3] == (x, y) for q in self.points[:i]), 0)
                    - P(pos)
                ).manhattanLength() < 16:
                    index = i
                    kind = "point"
                    break
        self.drag = (kind, pos, p, self.center, self.rotation, index, self.tilt)

    def mouseMoveEvent(self, e):
        self.cursor_xy = self.at(e.pos())
        if self.drag:
            kind, pos, p, center, a, index, t = self.drag
            delta = e.pos() - pos
            if kind == "pan":
                self.auto = False
                self.set_follow(False)
                self.center += p - self.cursor_xy
            elif kind == "rotate":
                self.auto = False
                self.rotation = a + delta.x() * 0.007
                if self.tilt:
                    self.tilt = max(0.15, min(1.23, t + delta.y() * 0.005))
        self.update()

    def mouseReleaseEvent(self, e):
        if not self.drag:
            return
        kind, pos, p, _, _, idx, _ = self.drag
        self.drag = None
        q = self.at(e.pos())
        small = (e.pos() - pos).manhattanLength() < 5
        if kind == "point":
            if small:
                self.selected.emit(idx)
            else:
                self.shifted.emit(idx, q.x(), q.y())
        elif kind == "add" and small:
            self.picked.emit(q.x(), q.y())
        elif kind == "measure":
            if not small:
                self.ruler = [p, q]
            elif len(self.ruler) == 1:
                self.ruler.append(q)
            else:
                self.ruler = [q]
        elif kind == "initial":
            if small:
                self.notice.emit("按住初始位置，拖出车头方向后松开")
            else:
                self.initial.emit(
                    p.x(), p.y(), math.atan2(q.y() - p.y(), q.x() - p.x())
                )
        self.update()

    def mouseDoubleClickEvent(self, e):
        if self.tool == "pan" and e.button() == Qt.LeftButton:
            q = self.at(e.pos())
            self.drag = None
            self.picked.emit(q.x(), q.y())

    def leaveEvent(self, e):
        self.cursor_xy = None
        self.update()

    def refresh(self, robot, velocity):
        description = self.bus.get("description", math.inf)
        if description and description is not self.description:
            self.description = description
            try:
                urdf = ET.fromstring(description.data)
                visual = urdf.find("link[@name='base_link']/visual")
                dims = tuple(
                    map(float, visual.find("geometry/box").get("size").split())
                )
                if len(dims) == 3 and all(0 < n < 10 for n in dims):
                    self.box_size = dims
                    self.top_z = (
                        float(visual.find("origin").get("xyz").split()[2]) + dims[2] / 2
                    )
                for sign, name in ((1, "mid360"), (-1, "mid360_secondary")):
                    for joint in urdf.findall("joint"):
                        if (
                            joint.find("child").get("link") == name
                            and joint.find("parent").get("link") == "base_link"
                        ):
                            x, y, z = map(
                                float, joint.find("origin").get("xyz").split()
                            )
                            self.sensor_offsets[sign] = (x, y, z)
            except (ET.ParseError, TypeError, AttributeError, IndexError, ValueError):
                self.notice.emit("模型几何不可用，显示底盘标称尺寸")
        self.robot = robot
        self.vel = velocity
        if robot:
            xy = robot[:2]
            if self.follow:
                self.center = P(*xy)
            if not self.trail or math.dist(xy, self.trail[-1]) > 0.025:
                self.trail.append(xy)
        self.update()

    def cloud(self, key, msg):
        cached = self.clouds.get(key)
        if cached and cached[0] is msg:
            return cached[1]
        if key in ("scan", "scan2"):
            r = np.asarray(msg.ranges)
            idx = np.flatnonzero(
                np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
            )
            angles = msg.angle_min + idx * msg.angle_increment
            xyz = np.column_stack(
                (r[idx] * np.cos(angles), r[idx] * np.sin(angles), np.zeros(len(idx)))
            )
        else:
            xyz = cloud_xyz(msg, 70000 if key == "world" else 6500)
        xyz = self.bus.xyz(msg, xyz)
        if xyz is not None:
            self.clouds[key] = (msg, xyz)
        return xyz

    def draw_cloud(self, p, key, msg):
        xyz = self.cloud(key, msg)
        if xyz is None or not len(xyz):
            return
        h = self.height()
        w = self.width()
        cache_key = (
            id(msg),
            h,
            w,
            self.center.x(),
            self.center.y(),
            self.scale,
            self.rotation,
            self.tilt,
            self.perspective,
            self.filter,
        )
        if key in self.raster and self.raster[key][0] == cache_key:
            p.drawImage(0, 0, self.raster[key][1])
            return
        x, y, z = xyz.T
        a = self.rotation
        c, s = math.cos(a), math.sin(a)
        dx = x - self.center.x()
        dy = y - self.center.y()
        depth = (dx * s + dy * c) * self.scale
        d = (
            1.0 + 0.46 * depth / h
            if self.tilt and self.perspective
            else np.ones_like(depth)
        )
        d = np.maximum(0.01, d)
        xx = (w * 0.5 + (dx * c - dy * s) * self.scale / d).astype(int)
        yy = (
            h * 0.5
            + 6
            - (depth * math.cos(self.tilt) + z * self.scale * math.sin(self.tilt)) / d
        ).astype(int)
        mask = (
            (xx >= 0)
            & (yy >= 0)
            & (xx < w - 2)
            & (yy < h - 2)
            & (d > 0.1)
            & (z >= self.filter[0])
            & (z <= self.filter[1])
        )
        xx = xx[mask]
        yy = yy[mask]
        if key in ("scan", "scan2"):
            p.setPen(G.QPen(Color(COLORS[key]), 3.4, Qt.SolidLine, Qt.RoundCap))
            p.drawPoints(G.QPolygonF([P(float(u), float(v)) for u, v in zip(xx, yy)]))
            return
        if not len(xx):
            return
        if self.tilt:
            # Paint farther samples first so the nearer point wins at each pixel.
            order = np.argsort(
                depth[mask] * math.sin(self.tilt)
                - z[mask] * self.scale * math.cos(self.tilt)
            )[::-1]
            xx, yy = xx[order], yy[order]
        pixels = np.zeros((h, w), np.uint32)
        if key == "world":
            level = np.clip((z[mask] + 0.2) * 115, 0, 245).astype(np.uint32)
            if self.tilt:
                level = level[order]
            color = 0xEF142069 + (level // 2 << 16) + (level // 2 << 8) + level // 3
        else:
            color = Color(COLORS[key]).rgba()
        for j in (0, 1):
            for k in (0, 1):
                pixels[yy + j, xx + k] = color
        image = G.QImage(pixels.data, w, h, w * 4, G.QImage.Format_ARGB32)
        if key == "world":
            self.raster[key] = (cache_key, image, pixels)
        p.drawImage(0, 0, image)

    def paintEvent(self, event):
        p = G.QPainter(self)
        sky = G.QLinearGradient(0, 0, 0, self.height())
        sky.setColorAt(0, Color("#b4dafe"))
        sky.setColorAt(0.62, Color("#d5d9fc"))
        sky.setColorAt(1, Color("#ffdeed"))
        p.fillRect(self.rect(), sky)
        p.setRenderHint(G.QPainter.Antialiasing)
        tr = self.transform()
        bus = self.bus

        def line(pts, color, width=1, style=Qt.SolidLine, closed=False):
            if len(pts) < 2:
                return
            poly = G.QPolygonF([tr.map(P(*xy)) for xy in pts])
            p.setBrush(Qt.NoBrush)
            p.setPen(G.QPen(Color(color), width, style, Qt.RoundCap, Qt.RoundJoin))
            if closed:
                p.drawPolygon(poly)
            else:
                p.drawPolyline(poly)

        def text(pos, s, color="#354875", size=12, bold=False):
            f = G.QFont("Noto Sans CJK SC")
            f.setPixelSize(size)
            f.setBold(bold)
            p.setFont(f)
            p.setPen(Color(color))
            p.drawText(
                C.QRectF(pos.x() - 160, pos.y() - 14, 320, 28), Qt.AlignCenter, s
            )

        def disc(pos, r, fill, stroke, w=1.0):
            p.setBrush(Color(fill))
            p.setPen(G.QPen(Color(stroke), w))
            p.drawEllipse(pos, r, r)

        for key in ("map", "global", "local"):
            if not self.layers[key]:
                continue
            msg = self.message if key == "map" else bus.get(key, 1.8)
            if not msg:
                continue
            pose = bus.tf(msg.header.frame_id)
            if not pose:
                continue
            if key not in self.images or self.images[key][0] is not msg:
                self.images[key] = (msg, grid_image(msg, cost=key != "map"))
            i = msg.info
            ox, oy, oa = origin(msg)
            local = G.QTransform()
            local.translate(*pose[:2])
            local.rotateRadians(pose[3])
            local.translate(ox, oy)
            local.rotateRadians(oa)
            local.scale(i.resolution, i.resolution)
            p.setTransform(local * tr)
            p.drawImage(0, 0, self.images[key][1])
            p.resetTransform()
        if self.layers["grid"]:
            step = 10 ** round(math.log10(55 / self.scale))
            step = step * 0.5 if step * self.scale > 120 else step
            bb = G.QPolygonF(
                [
                    self.at(v)
                    for v in (
                        self.rect().topLeft(),
                        self.rect().bottomLeft(),
                        self.rect().topRight(),
                        self.rect().bottomRight(),
                    )
                ]
            ).boundingRect()
            for axis in range(2):
                lo, hi, va, vb = (
                    (bb.left(), bb.right(), bb.top(), bb.bottom())
                    if axis == 0
                    else (bb.top(), bb.bottom(), bb.left(), bb.right())
                )
                for n in range(math.floor(lo / step), math.ceil(hi / step) + 1):
                    line(
                        [
                            (n * step, v) if not axis else (v, n * step)
                            for v in (va, vb)
                        ],
                        "#284b708f" if n % 5 == 0 else "#144b708f",
                    )
        if not self.message:
            text(
                P(self.width() / 2, self.height() / 2 - 14),
                "等待导航地图",
                "#54689a",
                20,
                True,
            )
            text(
                P(self.width() / 2, self.height() / 2 + 22),
                "ROS 2   /map    ·    尚未收到栅格数据",
                "#49548b",
                13,
            )
        if self.layers["trail"]:
            pts = list(self.trail)
            start = 0
            for i in range(1, len(pts)):
                if math.dist(pts[i], pts[i - 1]) > 1:
                    line(pts[start:i], "#bb3288", 2)
                    start = i
            line(pts[start:], "#bb3288", 2)
        for k in ("world", "primary", "secondary", "clear", "clear2", "scan", "scan2"):
            if self.layers[k]:
                msg = bus.get(k, 4 if k == "world" else 0.65)
                if msg:
                    self.draw_cloud(p, k, msg)
        route = [(x, y) for _, x, y, _ in self.points]
        if self.layers["route"] and self.connect:
            line(route, "#b64c5381", 1.5, Qt.DashLine)
        for key, color in [
            ("plan", "#2159d6"),
            ("localplan", "#007552"),
            ("footprint", "#8b470b"),
        ]:
            msg = bus.get(key, 4 if key == "plan" else 0.7)
            if not msg or not self.layers[key]:
                continue
            if key != "footprint" and not self.active:
                continue
            t = bus.tf(msg.header.frame_id)
            if not t:
                continue
            coords = (
                msg.polygon.points
                if key == "footprint"
                else [v.pose.position for v in msg.poses]
            )
            trans = G.QTransform()
            trans.translate(*t[:2])
            trans.rotateRadians(t[3])
            pts = [(v.x(), v.y()) for v in (trans.map(P(o.x, o.y)) for o in coords)]
            if key == "footprint":
                line(pts, color, 1.5, Qt.DashLine, True)
            else:
                line(pts, "#35499bff", 9)
                line(pts, color, 3.5)
        if self.layers["route"]:
            for i, xy in enumerate(route):
                pos = tr.map(P(*xy))
                repetitions = route[:i].count(xy)
                if repetitions:
                    offset = P(29 * repetitions, 0)
                    p.setPen(G.QPen(Color("#eafaff"), 1))
                    p.drawLine(pos, pos + offset)
                    pos += offset
                current = i == self.current
                if current:
                    disc(pos, 17, "#354092ff", "#4d58b7")
                disc(
                    pos,
                    11.5,
                    (
                        "#168f79"
                        if i < self.completed
                        else ("#256bdd" if current else "#534a98")
                    ),
                    "#eafaff",
                    1.6,
                )
                text(pos, str(i + 1), "#ffffff", 12, True)
        if self.active:
            pos = tr.map(P(*self.active))
            disc(pos, 19, "#142de6c2", "#008667", 2)
            text(pos + P(0, -32), "当前目标", "#006749", 12, True)
        if self.robot:
            x, y, z, a = self.robot
            pos = tr.map(P(x, y))
            cs = math.cos(a)
            sn = math.sin(a)

            def body(u, v, height=None):
                anchor = P(x + u * cs - v * sn, y + u * sn + v * cs)
                pt = tr.map(anchor)
                if self.tilt:
                    d = anchor.x() * tr.m13() + anchor.y() * tr.m23() + tr.m33()
                    pt -= P(
                        0.0,
                        (z + (self.top_z if height is None else height))
                        * self.scale
                        * math.sin(self.tilt)
                        / max(d, 0.1),
                    )
                return pt

            def rect(u, v, l, b, fill, edge):
                p.setPen(G.QPen(Color(edge), 1.3))
                p.setBrush(Color(fill))
                p.drawPolygon(
                    G.QPolygonF(
                        [
                            body(u + i * l, v + j * b)
                            for i, j in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
                        ]
                    )
                )

            disc(pos, max(15.0, self.scale * 0.46), "#223a9fff", "#7859acff")
            half_x, half_y, height = self.box_size
            half_x *= 0.5
            half_y *= 0.5
            if self.tilt:
                ring = [
                    (-half_x, -half_y),
                    (half_x, -half_y),
                    (half_x, half_y),
                    (-half_x, half_y),
                ]
                p.setPen(G.QPen(Color("#5e8fbc"), 1))
                for j, (u1, u2) in enumerate(zip(ring, ring[1:] + ring[:1])):
                    p.setBrush(Color("#0c2944" if j % 2 else "#164167"))
                    p.drawPolygon(
                        G.QPolygonF(
                            [
                                body(*u1, self.top_z - height),
                                body(*u2, self.top_z - height),
                                body(*u2),
                                body(*u1),
                            ]
                        )
                    )
            pos = body(0, 0)
            rect(0, 0, half_x, half_y, "#164572", "#91cbff")
            for u in (-0.209, 0.209):
                for v in (-0.215, 0.215):
                    rect(u, v, 0.083, 0.047, "#071526", "#85a6c9")
            disc(pos, max(5.0, self.scale * 0.142), "#3f9aff", "#e5f4ff")
            p.setPen(Qt.NoPen)
            p.setBrush(Color("#ffffff"))
            p.drawPolygon(
                G.QPolygonF([body(0.43, 0), body(0.19, 0.092), body(0.19, -0.092)])
            )
            for sign, key in ((1, "scan"), (-1, "scan2")):
                scan = bus.get(key, 0.65)
                if not scan:
                    continue
                pt = body(*self.sensor_offsets[sign])
                disc(pt, 3.2, COLORS[key], "#0e2434")
                if self.layers["mount"]:
                    frame = bus.tf("mid360_secondary" if sign < 0 else "mid360")
                    r = scan.range_max
                    if frame and math.isfinite(r):
                        line(
                            [
                                (frame[0] + r * math.cos(t), frame[1] + r * math.sin(t))
                                for t in np.linspace(0, math.tau, 100)
                            ],
                            COLORS[key],
                            1,
                            Qt.DotLine,
                        )
            vx, vy = self.vel
            if math.hypot(vx, vy) > 0.025:
                target = tr.map(P(x + vx * 1.8, y + vy * 1.8))
                delta = target - pos
                angle = math.atan2(delta.y(), delta.x())
                p.setPen(G.QPen(Color("#007552"), 3, Qt.SolidLine, Qt.RoundCap))
                p.drawLine(pos, target)
                for sign in (-1, 1):
                    p.drawLine(
                        target,
                        target
                        - P(
                            8 * math.cos(angle + sign * 0.56),
                            8 * math.sin(angle + sign * 0.56),
                        ),
                    )
        ruler = list(self.ruler)
        if self.drag and self.drag[0] in ("measure", "initial", "point"):
            ruler = [self.drag[2]]
        if len(ruler) == 1 and self.cursor_xy is not None:
            ruler.append(self.cursor_xy)
        if len(ruler) == 2:
            a, b = ruler
            p.setPen(G.QPen(Color("#b45d00"), 2, Qt.DotLine))
            p.drawLine(tr.map(a), tr.map(b))
            text(
                tr.map((a + b) * 0.5) - P(0, 17),
                f"{math.hypot(a.x()-b.x(),a.y()-b.y()):.2f} m",
                "#8a3f00",
                14,
                True,
            )
        h = self.height()
        w = self.width()
        length = 10 ** round(math.log10(68 / self.scale))
        if length * self.scale > 120:
            length *= 0.5
        text(P(24 + length * self.scale / 2, h - 53), f"{length:g} m", "#344375")
        p.setPen(G.QPen(Color("#344375"), 1.6))
        p.drawPolyline(
            G.QPolygonF(
                [
                    P(24, h - 45),
                    P(24, h - 39),
                    P(24 + length * self.scale, h - 39),
                    P(24 + length * self.scale, h - 45),
                ]
            )
        )
        if self.cursor_xy is not None:
            text(
                P(w - 119, h - 22),
                f"X {self.cursor_xy.x():.2f}   Y {self.cursor_xy.y():.2f}  m",
                "#344375",
            )
        pos = P(w - 40, 99)
        disc(pos, 22, "#f7ffffff", "#8f99ce")
        p.translate(pos)
        p.rotate(-math.degrees(self.rotation))
        p.setPen(Qt.NoPen)
        for d, clr in ((1, "#3751bc"), (-1, "#f280a8")):
            p.setBrush(Color(clr))
            p.drawPolygon(G.QPolygonF([P(0, -16 * d), P(-6, 0), P(6, 0)]))
        p.end()
