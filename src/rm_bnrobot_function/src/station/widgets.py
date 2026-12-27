"""Shared controls, palette and live motion instrument."""

import math
from collections import deque
from functools import lru_cache
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W, QtSvg

Qt = C.Qt
FG = "#29345e"
MUTED = "#526189"
BLUE = "#2159d6"
AMBER = "#994900"
RED = "#c91c44"
GREEN = "#007552"
STYLE = """
QWidget{color:#29345e;font:14px "Noto Sans CJK SC";outline:none}
QMainWindow,QDialog,#root,QMenu{background:#f5f5ff}
#panel{background:qlineargradient(x1:0,y1:0,x2:0.18,y2:1,stop:0 #eff7ff,stop:0.56 #fbfbff,stop:1 #fff0f7)}
#header{background:qlineargradient(x1:0,y1:0,x2:1,y2:0.08,stop:0 #dceeff,stop:0.32 #c7eaff,stop:0.52 #97d3ff,stop:0.71 #e5ddff,stop:1 #ffe1ee)}
#header{border-bottom:1px solid #c2c9ee}
QSplitter::handle{background:#bac8ea}
QSplitter::handle:hover{background:#879bfd}
QPushButton,QComboBox,QLineEdit,QDoubleSpinBox{background:#ffffff;border:1px solid #c6d0ee;border-radius:10px;padding:0 7px;min-height:32px}
QPushButton:hover,QComboBox:hover{background:#ffeaf4;border-color:#e792bd}
QPushButton:checked{background:#e5e6ff;color:#453499;border-color:#9a94ef}
QPushButton#primary{background:qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #3464d9, stop:1 #7945c1);border-color:#556aea;color:white;font-weight:bold}
QPushButton#primary:hover{background:#694bc4}
QPushButton#danger{background:#d51c46;color:white;border-color:#d71b45;font-weight:bold}
QPushButton#danger:hover{background:#bd1236}
QPushButton:disabled,QPushButton#primary:disabled{color:#7883a2;background:#edeff9;border-color:#d6dbed}
QFrame#group{background:#f7ffffff;border:1px solid #b8c5ec;border-radius:8px}
#group QPushButton{background:transparent;padding:0;border:none}
#group QPushButton:hover{background:#ffebf6}
#group QPushButton:checked{background:#d7daff;color:#403288}
QFrame#line{background:#d3daef;max-height:1px}
QAbstractItemView{background:#ffffff;selection-background-color:#5958bf;selection-color:white;border:1px solid #b5c4ea}
QScrollArea,QScrollArea>QWidget>QWidget,QListWidget{background:transparent;border:0}
QScrollBar:vertical{width:6px;background:transparent}
QScrollBar::handle:vertical{background:#b7b6e3;min-height:30px;border-radius:3px}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0}
QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical{background:none}
QCheckBox{spacing:8px;min-height:28px}
QCheckBox::indicator{width:14px;height:14px;border:1px solid #92a3d8;border-radius:4px;background:#ffffff}
QCheckBox::indicator:checked{background:#685cdd;border:2px solid #5248c2;width:12px;height:12px}
QPlainTextEdit{background:#ffffff;border:1px solid #b4bde6}
QProgressBar{background:#dbe1f6;border:none;max-height:4px}QProgressBar::chunk{background:#e177b4}
QToolTip{background:#22344a;color:white;border:1px solid #364c66;padding:5px}
"""
paths = {
    "logo": "M12 2L22 21L12 16L2 21Z M12 9V16",
    "open": "M3 6h7l2 3h9v11H3z M3 12h18",
    "save": "M4 3h13l4 4v14H4z M8 3v6h8V3 M8 21v-8h9v8",
    "plus": "M12 5v14M5 12h14",
    "minus": "M5 12h14",
    "up": "M5 15l7-7 7 7",
    "down": "M5 9l7 7 7-7",
    "del": "M3 6h18M9 6V3h6v3M6 6l1 15h10l1-15M10 10v7M14 10v7",
    "edit": "M4 16L17 3l4 4L8 20l-5 1z M14 6l4 4",
    "pan": "M12 2v20M2 12h20M9 5l3-3 3 3M9 19l3 3 3-3M5 9l-3 3 3 3M19 9l3 3-3 3",
    "add": "M19 10C19 15 12 22 12 22S5 15 5 10a7 7 0 1 1 14 0M15 10a3 3 0 1 1-6 0a3 3 0 1 1 6 0",
    "measure": "M3 16L16 3l5 5L8 21zM7 12l3 3M10 9l2 2M13 6l3 3",
    "fit": "M3 9V3h6M15 3h6v6M21 15v6h-6M9 21H3v-6",
    "focus": "M12 2v5M12 17v5M2 12h5M17 12h5M20 12a8 8 0 1 1-16 0a8 8 0 1 1 16 0",
    "play": "M6 4l13 8-13 8Z",
    "pause": "M8 5v14M16 5v14",
    "stop": "M5 5h14v14H5z",
    "log": "M3 5h18v14H3zM7 9l3 3-3 3M13 15h4",
    "left": "M3 4h18v16H3zM9 4v16",
    "right": "M3 4h18v16H3zM15 4v16",
    "check": "M4 13l5 5L20 6",
    "alert": "M8 2h8l6 6v8l-6 6H8l-6-6V8Z M12 7v6M12 17v.2",
    "layers": "M2 8l10-5 10 5-10 5zM2 12l10 5 10-5M2 16l10 5 10-5",
    "cube": "M3 7l9-5 9 5v10l-9 5-9-5zM3 7l9 5 9-5M12 12v10",
    "undo": "M3 10a9 9 0 1 1 1 7M3 4v6h6",
}


@lru_cache(None)
def icon(key, color="#475598"):
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24"><path d="{paths[key]}" stroke="{color}" stroke-width="1.8" fill="none" stroke-linecap="round" stroke-linejoin="round"/></svg>'
    pix = G.QPixmap(64, 64)
    pix.fill(Qt.transparent)
    p = G.QPainter(pix)
    QtSvg.QSvgRenderer(svg.encode()).render(p)
    p.end()
    return G.QIcon(pix)


def button(title, fn, key=None, tip="", width=0, check=False, kind=""):
    b = W.QPushButton(title)
    b.setCheckable(check)
    b.setObjectName(kind)
    if key:
        b.setIcon(icon(key, "#fff" if kind else "#475598"))
        b.setIconSize(C.QSize(18, 18))
    if width:
        b.setFixedWidth(width)
    b.setToolTip(tip or title)
    b.setAccessibleName(tip or title)
    b.clicked.connect(fn)
    return b


def label(t="", color=FG, size=14, bold=False, mono=False):
    l = W.QLabel(t)
    l.setTextFormat(Qt.PlainText)
    l.setStyleSheet(
        f"color:{color};font-size:{size}px;"
        + ("font-weight:bold;" if bold else "")
        + ('font-family:"DejaVu Sans Mono";' if mono else "")
    )
    return l


def write(l, t, color=None):
    if t != l.text():
        l.setText(t)
    if color and l.property("tone") != color:
        l.setStyleSheet("color:" + color + ";font-size:13px;")
        l.setProperty("tone", color)


def box(parent=None, hor=False, m=0, g=8):
    b = (W.QHBoxLayout if hor else W.QVBoxLayout)(parent)
    b.setContentsMargins(m, m, m, m)
    b.setSpacing(g)
    return b


def row(layout, *items):
    b = box(hor=True, g=6)
    for w in items:
        if w is None:
            b.addStretch()
        else:
            b.addWidget(w)
    layout.addLayout(b)
    return b


def line(l):
    f = W.QFrame()
    f.setObjectName("line")
    f.setFixedHeight(1)
    l.addWidget(f)


def spin(lo, hi, val, d=2):
    w = W.QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(d)
    w.setValue(val)
    w.setSingleStep(0.1)
    return w


class Waypoint(W.QStyledItemDelegate):
    def sizeHint(self, opt, index):
        return C.QSize(140, 56)

    def paint(self, p, opt, index):
        p.save()
        p.setRenderHint(G.QPainter.Antialiasing)
        r = opt.rect.adjusted(0, 2, -1, -2)
        active = opt.state & W.QStyle.State_Selected
        name, x, y, z = index.data(Qt.UserRole)
        state = index.data(Qt.UserRole + 1)
        p.setBrush(G.QColor("#ffe5f2" if active else "#ffffff"))
        p.setPen(G.QColor("#ed8eb7" if active else "#d3d9f5"))
        p.drawRoundedRect(r, 11, 11)
        mid = r.center().y()
        color = G.QColor(
            GREEN if state == "done" else BLUE if active or state == "now" else MUTED
        )
        p.setBrush(G.QColor("#ffffff"))
        p.setPen(color)
        p.drawEllipse(C.QPoint(r.left() + 22, mid), 12, 12)
        f = G.QFont("DejaVu Sans Mono")
        f.setPixelSize(12)
        p.setFont(f)
        p.drawText(
            C.QRect(r.left() + 8, mid - 13, 28, 26),
            Qt.AlignCenter,
            str(index.row() + 1),
        )
        p.setPen(G.QColor(FG))
        f.setPixelSize(14)
        f.setBold(True)
        p.setFont(f)
        p.drawText(
            r.left() + 45,
            mid - 3,
            p.fontMetrics().elidedText(name, Qt.ElideRight, r.width() - 80),
        )
        p.setPen(G.QColor(MUTED))
        f.setBold(False)
        f.setPixelSize(12)
        p.setFont(f)
        p.drawText(r.left() + 45, mid + 16, f"X {x:.2f}   Y {y:.2f}")
        if state:
            icon("check" if state == "done" else "play", color.name()).paint(
                p, C.QRect(r.right() - 26, mid - 9, 17, 17)
            )
        p.restore()


class Instrument(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setFixedHeight(93)
        self.history = deque(maxlen=100)
        self.v = None

    def push(self, v):
        self.v = v
        self.history.append(math.hypot(*v) if v else None)
        self.update()

    def paintEvent(self, e):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        w = self.width()
        a = C.QPointF(w - 40, 44)
        p.setPen(G.QPen(G.QColor("#96a3da"), 1))
        p.setBrush(G.QColor("#f1f4ff"))
        p.drawEllipse(a, 36.0, 36.0)
        p.drawEllipse(a, 20.0, 20.0)
        for angle in range(0, 360, 15):
            v = C.QPointF(math.cos(math.radians(angle)), math.sin(math.radians(angle)))
            p.drawLine(a + v * 32, a + v * 36)
        p.drawLine(a - C.QPointF(31, 0), a + C.QPointF(31, 0))
        p.drawLine(a - C.QPointF(0, 31), a + C.QPointF(0, 31))
        f = G.QFont("DejaVu Sans Mono")
        f.setPixelSize(34)
        f.setBold(True)
        p.setFont(f)
        p.setPen(G.QColor(FG))
        p.drawText(0, 43, f"{math.hypot(*self.v):.2f}" if self.v else "—")
        f.setPixelSize(13)
        f.setBold(False)
        p.setFont(f)
        p.setPen(G.QColor(MUTED))
        p.drawText(92, 43, "m/s")
        p.setPen(G.QPen(G.QColor(BLUE), 2))
        if self.v:
            v = C.QPointF(self.v[0], -self.v[1]) * 48.0
            p.drawLine(a, a + v)
            p.setBrush(G.QColor(BLUE))
            p.drawEllipse(a + v, 3.0, 3.0)
        prev = None
        peak = max([v for v in self.history if v] + [0.55])
        for i, speed in enumerate(reversed(self.history)):
            if speed is None:
                prev = None
                continue
            pt = C.QPointF((w - 100) * (1 - i / 100.0), 87 - 29 * speed / peak)
            if prev is not None:
                p.drawLine(prev, pt)
            prev = pt
        p.end()
