"""Original resolution-independent artwork for the morning flight theme."""

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W, QtSvg

PILOT = b"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 120 120">
<defs>
<linearGradient id="hair" x2="0" y2="1"><stop stop-color="#ecfaff"/><stop offset=".52" stop-color="#9fdbff"/><stop offset="1" stop-color="#938aed"/></linearGradient>
<linearGradient id="eye" x2="0" y2="1"><stop stop-color="#343266"/><stop offset=".52" stop-color="#5452ce"/><stop offset="1" stop-color="#56ebfa"/></linearGradient>
</defs>
<circle cx="60" cy="63" r="54" fill="#ffdfeb"/>
<g stroke="#484276" stroke-linejoin="round" stroke-linecap="round" stroke-width="2.6">
<path fill="url(#hair)" d="M18 48Q14 26 22 6Q38 10 47 23Q57 19 73 22Q86 10 101 6Q107 28 101 47Q111 67 104 84L110 96L98 94L101 104L80 100H37L19 104L23 94L9 96L16 83Q9 67 18 48Z"/>
<path stroke="none" fill="#f695bf" d="M23 38L25 14L41 26ZM80 26L97 14L98 38Z"/>
<path fill="#6461b9" d="M35 110Q38 89 60 88Q83 89 86 110Q61 123 35 110Z"/>
<path fill="#fff" d="M39 100L54 110L60 102L66 110L81 100L74 93H46Z"/>
<path fill="#ff8cad" d="M61 106L51 102V114L60 110L69 114V102Z"/>
<path fill="#fff2e3" d="M21 62Q18 98 60 99Q101 98 99 62L93 40H29Z"/>
<path fill="url(#hair)" d="M18 75C-1 35 44 11 61 22Q53 5 72 4Q62 10 67 21C95 18 119 51 98 81L91 63L89 82Q80 72 81 52L76 60L63 41Q65 57 49 62L51 47Q41 60 31 61L29 84Q21 76 24 59Z"/>
<path fill="none" stroke="white" stroke-width="4" d="M26 44L32 39M39 35L45 33M73 34L80 37"/>
<path fill="#584b94" d="M18 61Q5 60 9 80L19 82ZM101 61Q115 60 111 80L100 82Z"/>
<path fill="none" stroke="#89eeff" d="M14 68V75M106 68V75"/>
<g fill="url(#eye)"><ellipse cx="43" cy="73" rx="7" ry="10"/><ellipse cx="76" cy="73" rx="7" ry="10"/></g>
<path fill="none" stroke-width="3.8" d="M34 62L37 66Q43 61 50 66M85 62L82 66Q76 61 69 66"/>
<g stroke="none" fill="white"><circle cx="41" cy="69" r="3.4"/><circle cx="74" cy="69" r="3.4"/><circle cx="46" cy="77" r="1.5"/><circle cx="79" cy="77" r="1.5"/></g>
<g stroke="none" fill="#ffacc1"><ellipse cx="34" cy="84" rx="6" ry="3"/><ellipse cx="86" cy="84" rx="6" ry="3"/></g>
<path fill="none" stroke-width="2" d="M56 86Q60 91 64 86M101 80Q100 94 84 92"/>
<path stroke="#ae5787" fill="#ff93b9" stroke-width="1.6" d="M91 40L94 47L102 48L96 53L97 61L90 56L83 60L85 52L80 46L88 46Z"/>
</g></svg>"""


class Pilot(W.QWidget):
    def __init__(self, size):
        super().__init__()
        self.setFixedSize(size, size)
        self.art = QtSvg.QSvgRenderer(PILOT, self)

    def paintEvent(self, event):
        painter = G.QPainter(self)
        self.art.render(painter)


class Sky(W.QFrame):
    def paintEvent(self, event):
        super().paintEvent(event)
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        p.setPen(C.Qt.NoPen)
        p.translate(self.width() * 0.54, 0)
        p.scale(min(1.6, max(0.1, (self.width() - 850) / 500)), 1)
        for x, y, r in [
            (-189, 65, 24),
            (-163, 56, 16),
            (-137, 67, 22),
            (-102, 67, 32),
            (-68, 68, 18),
            (132, 72, 26),
            (167, 60, 29),
            (205, 50, 43),
            (250, 63, 27),
        ]:
            p.setBrush(G.QColor("#bdffffff"))
            p.drawEllipse(C.QPointF(x, y), r, r)
        p.setPen(G.QPen(G.QColor("#ffffff"), 2, C.Qt.DashLine))
        path = G.QPainterPath(C.QPointF(-203, 55))
        path.cubicTo(-110, 4, -65, 65, 68, 22)
        p.drawPath(path)
        p.setPen(C.Qt.NoPen)
        p.setBrush(G.QColor("#5662bf"))
        p.drawPolygon(
            G.QPolygonF(
                [C.QPointF(x, y) for x, y in [(72, 20), (108, 9), (87, 32), (86, 22)]]
            )
        )
        p.setBrush(G.QColor("white"))
        p.drawPolygon(
            G.QPolygonF([C.QPointF(x, y) for x, y in [(72, 20), (108, 9), (86, 22)]])
        )
        for x, y, s in [(-110, 13, 6), (-11, 47, 5), (140, 13, 5), (53, 11, 3)]:
            p.drawPolygon(
                G.QPolygonF(
                    [
                        C.QPointF(x + a * s, y + b * s)
                        for a, b in [
                            (0, -1.4),
                            (0.3, -0.3),
                            (1, 0),
                            (0.3, 0.3),
                            (0, 1.4),
                            (-0.3, 0.3),
                            (-1, 0),
                            (-0.3, -0.3),
                        ]
                    ]
                )
            )
        for x, y, a in [
            (-146, 25, 16),
            (-67, 51, 63),
            (10, 13, -51),
            (116, 43, 24),
            (180, 26, -18),
        ]:
            p.save()
            p.translate(x, y)
            p.rotate(a)
            p.setBrush(G.QColor("#ff93b9"))
            path = G.QPainterPath(C.QPointF(0, 6))
            path.cubicTo(-3, 4, -6, -2, -2, -6)
            path.lineTo(0, -4)
            path.lineTo(2, -6)
            path.cubicTo(6, -2, 3, 4, 0, 6)
            p.drawPath(path)
            p.restore()
