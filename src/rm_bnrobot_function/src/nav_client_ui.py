#!/usr/bin/env python3
"""Qt desktop console for the shared navigation client; never opens CAN hardware."""
import math
import json
import os
import re
import sys
import time
from pathlib import Path
import numpy as np
import yaml
from PyQt5 import QtCore, QtGui, QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from nav_msgs.msg import OccupancyGrid, Path as NavigationPath
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from rm_interfaces.msg import Goal, NavigationStatus
from rm_interfaces.srv import ConfigureOrbit, ConfigurePatrol
from ament_index_python.packages import get_package_share_directory


CONSOLE_STYLE = """
QWidget { color: #eeeeee; font-family: "Noto Sans CJK SC", sans-serif; font-size: 13px;
    selection-background-color: #5b5b5b; selection-color: white; }
QMainWindow, QWidget#workspace, QScrollArea, QWidget#editor { background: #141414; }
QLabel#title { font-size: 23px; font-weight: 700; }
QLabel#section { font-size: 16px; font-weight: 700; }
QLabel#hint { color: #b8b8b8; }
QFrame#status { background: #242424; border-top: 1px solid #555555; }
QSplitter::handle { background: #383838; }
QPushButton, QComboBox, QLineEdit, QDoubleSpinBox {
    background: #242424; border: 1px solid #535353; border-radius: 3px;
    padding: 4px 8px; min-height: 21px;
}
QPushButton:hover, QComboBox:hover { background: #343434; border-color: #858585; }
QPushButton:pressed { background: #444444; }
QPushButton:focus, QComboBox:focus, QLineEdit:focus, QDoubleSpinBox:focus,
QTableWidget:focus { border-color: #dddddd; }
QPushButton#start { background: #dddddd; color: #141414; font-weight: 700; border-color: #dddddd; }
QPushButton#start:hover { background: white; }
QPushButton#emergency { font-weight: 700; border: 2px solid #bbbbbb; }
QPushButton:disabled, QPushButton#start:disabled, QDoubleSpinBox:disabled {
    color: #8c8c8c; background: #1e1e1e; border-color: #383838;
}
QTableWidget, QTextEdit, QComboBox QAbstractItemView {
    background: #1b1b1b; border: 1px solid #414141; alternate-background-color: #232323;
}
QHeaderView { background: #202020; }
QHeaderView::section, QTableCornerButton::section {
    background: #292929; color: #cecece; padding: 3px; border: 0;
    border-bottom: 1px solid #414141;
}
QTextEdit { background: #1b1b1b; padding: 4px; }
QToolTip { color: #eeeeee; background: #292929; border: 1px solid #666666; }
"""


class MapView(W.QGraphicsView):
    selected = QtCore.pyqtSignal(float, float)
    def __init__(self):
        super().__init__();self.setScene(W.QGraphicsScene(self))
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setDragMode(W.QGraphicsView.ScrollHandDrag)
        self.setFrameShape(W.QFrame.NoFrame)
        self.setBackgroundBrush(QtGui.QColor('#0b0b0b'))
        self.message=None;self.map_item = None;self.overlays=[];self.robot=None;self.has_map=False
        self.plan_item=None

    def drawForeground(self,painter,rect):
        super().drawForeground(painter,rect)
        if not self.has_map:
            painter.save()
            painter.resetTransform()
            painter.setPen(QtGui.QColor('#b8b8b8'))
            painter.drawText(self.viewport().rect(),QtCore.Qt.AlignCenter,'等待地图数据')
            painter.restore()

    def show_plan(self,points,stale=False):
        if self.plan_item is None:
            self.plan_outline=self.scene().addPath(QtGui.QPainterPath())
            self.plan_outline.setZValue(1)
            outline=QtGui.QPen(QtGui.QColor('#151515'),5)
            outline.setCosmetic(True)
            self.plan_outline.setPen(outline)
            self.plan_item=self.scene().addPath(QtGui.QPainterPath())
            self.plan_item.setZValue(2)
        path=QtGui.QPainterPath()
        if points:
            path.moveTo(points[0][0],-points[0][1])
            for x,y in points[1:]:path.lineTo(x,-y)
        pen=QtGui.QPen(QtGui.QColor('#bebebe' if stale else '#ffffff'),3)
        pen.setCosmetic(True)
        if stale:pen.setStyle(QtCore.Qt.DashLine)
        self.plan_outline.setPath(path)
        self.plan_item.setPen(pen);self.plan_item.setPath(path)
    def wheelEvent(self,event):
        self.setTransformationAnchor(W.QGraphicsView.AnchorUnderMouse)
        scale=1.15 if event.angleDelta().y()>0 else 1/1.15;self.scale(scale,scale)
    def mouseDoubleClickEvent(self,event):
        if self.has_map:
            p=self.mapToScene(event.pos())
            if self.map_item.contains(self.map_item.mapFromScene(p)):self.selected.emit(p.x(),-p.y())
        super().mouseDoubleClickEvent(event)
    def show_map(self,msg):
        if msg.header.frame_id!='map' or msg.info.width==0:return
        self.message=msg
        a=np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width)
        shade=np.where(a<0,28,np.where(a>=65,200,80)).astype(np.uint8)
        rgb=np.repeat(np.flipud(shade)[:,:,None],3,axis=2).copy()
        image=QtGui.QImage(rgb.data,msg.info.width,msg.info.height,msg.info.width*3,QtGui.QImage.Format_RGB888).copy()
        if self.map_item is None:self.map_item=self.scene().addPixmap(QtGui.QPixmap.fromImage(image))
        else:self.map_item.setPixmap(QtGui.QPixmap.fromImage(image))
        q=msg.info.origin.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        transform=QtGui.QTransform();transform.translate(msg.info.origin.position.x,-msg.info.origin.position.y)
        transform.rotate(-math.degrees(yaw));transform.scale(msg.info.resolution,msg.info.resolution)
        transform.translate(0,-msg.info.height);self.map_item.setTransform(transform)
        self.map_item.setZValue(-10)
        if not self.has_map:self.has_map=True;self.fit_map()
    def value_at(self,x,y):
        if self.message is None:return None
        info=self.message.info;q=info.origin.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c,s=math.cos(yaw),math.sin(yaw)
        dx=x-info.origin.position.x;dy=y-info.origin.position.y
        col=math.floor((c*dx+s*dy)/info.resolution);row=math.floor((-s*dx+c*dy)/info.resolution)
        if not (0<=row<info.height and 0<=col<info.width):return -1
        return self.message.data[row*info.width+col]
    def fit_map(self):
        if self.map_item:self.fitInView(self.map_item.sceneBoundingRect().adjusted(-.5,-.5,.5,.5),QtCore.Qt.KeepAspectRatio)
    def show_points(self,points,connect=False,orbit_radius=None,orbit_center=-1):
        for item in self.overlays:self.scene().removeItem(item)
        self.overlays=[]
        pen=QtGui.QPen(QtGui.QColor('#bbbbbb'),2,QtCore.Qt.DotLine)
        pen.setCosmetic(True)
        orbit_pen=QtGui.QPen(QtGui.QColor('#dddddd'),2,QtCore.Qt.DashLine)
        orbit_pen.setCosmetic(True)
        for i,(name,x,y,z) in enumerate(points):
            if i and connect:
                prev=points[i-1];self.overlays.append(self.scene().addLine(prev[1],-prev[2],x,-y,pen))
            dot=self.scene().addEllipse(-4,-4,8,8,QtGui.QPen(QtCore.Qt.white,2),QtGui.QBrush(QtGui.QColor('#202020')))
            dot.setFlag(W.QGraphicsItem.ItemIgnoresTransformations)
            dot.setPos(x,-y);dot.setZValue(3)
            text=self.scene().addSimpleText(f'{i+1}  {name}',QtGui.QFont('DejaVu Sans',9))
            text.setBrush(QtCore.Qt.white)
            text.setFlag(W.QGraphicsItem.ItemIgnoresTransformations)
            text.setParentItem(dot);text.setPos(8,-text.boundingRect().height()/2)
            backing=W.QGraphicsRectItem(text.boundingRect().adjusted(-2,0,2,0),text)
            backing.setFlag(W.QGraphicsItem.ItemStacksBehindParent)
            backing.setPen(QtGui.QPen(QtCore.Qt.NoPen));backing.setBrush(QtGui.QColor('#202020'))
            self.overlays.append(dot)
            if orbit_radius is not None and i==orbit_center:
                r=orbit_radius
                self.overlays.append(self.scene().addEllipse(x-r,-y-r,2*r,2*r,orbit_pen))
    def show_robot(self,x,y,yaw):
        if self.robot:self.scene().removeItem(self.robot)
        polygon=QtGui.QPolygonF([QtCore.QPointF(9,0),QtCore.QPointF(-6,-6),QtCore.QPointF(-4,0),QtCore.QPointF(-6,6)])
        self.robot=self.scene().addPolygon(polygon,QtGui.QPen(QtGui.QColor('#141414'),1.5),QtGui.QBrush(QtCore.Qt.white))
        self.robot.setFlag(W.QGraphicsItem.ItemIgnoresTransformations)
        self.robot.setPos(x,-y);self.robot.setRotation(-math.degrees(yaw));self.robot.setZValue(5)


class NavigationConsole(W.QMainWindow):
    def __init__(self,node):
        super().__init__();self.node=node;self.last_status=-math.inf;self.applied=False;self.busy=False;self.editor_revision=0;self.last_client_state=None
        self.plan=None;self.plan_received=-math.inf;self.current_status=None;self.target_key=None
        self.setWindowTitle('巡检导航控制台 · Nav2');self.resize(1250,900)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,node)
        self.clients={name:node.create_client(Trigger,'/navigation/client/'+name) for name in ['start','pause','stop']}
        self.configure=node.create_client(ConfigurePatrol,'/navigation/client/configure')
        self.configure_orbit=node.create_client(ConfigureOrbit,'/navigation/client/configure_orbit')
        self.decision=node.create_client(ConfigurePatrol,'/navigation/decision/configure')
        self.emergency=node.create_publisher(Bool,'/emergency_stop',10)
        self.map_sub=node.create_subscription(OccupancyGrid,'/map',self.receive_map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.status_sub=node.create_subscription(NavigationStatus,'/navigation/client/status',self.receive_status,10)
        self.plan_sub=node.create_subscription(NavigationPath,'/plan',self.receive_plan,1)
        self.recovery_sub=node.create_subscription(String,'/navigation/recovery_status',self.receive_recovery,1)
        self.spin_sub=node.create_subscription(Bool,'/spin_active',lambda m:self.spin_label.setText('自动自旋：执行中' if m.data else '自动自旋：未执行'),10)
        self.build_ui();self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(50)
        self.status_timer=QtCore.QTimer(self);self.status_timer.timeout.connect(self.refresh_pose);self.status_timer.start(300)
        default=node.declare_parameter('patrol_file',str(Path(get_package_share_directory('nav_plan'))/'config/patrol/custom_room_test.yaml')).value
        navigation_mode=node.declare_parameter('navigation_mode','prior').value
        start_empty=node.declare_parameter('ui_start_empty',False).value
        if navigation_mode=='explore':
            self.mode.setCurrentIndex(self.mode.findData('explore'));self.file.clear();self.note('无先验地图模式：等待 SLAM 地图，目标由探索器自动生成')
        elif start_empty:
            simulated = node.get_parameter('use_sim_time').value
            self.mode.setCurrentIndex(self.mode.findData('test' if simulated else 'manual'))
            self.file.clear()
            self.loop.setChecked(False)
            self.note('请添加目标点。开始后将按表格顺序执行全部目标一遍。' if simulated else
                      '请添加目标点。多个点可选择按列表巡检或途经点导航。')
        elif Path(default).is_file():self.load_file(default)
        self.explore_sub=node.create_subscription(String,'/exploration/status',self.receive_exploration,10)
    def build_ui(self):
        self.setStyleSheet(CONSOLE_STYLE)
        root=W.QWidget()
        root.setObjectName('workspace')
        self.setCentralWidget(root)
        layout=W.QVBoxLayout(root)
        layout.setContentsMargins(20,12,20,14)
        layout.setSpacing(10)
        header=W.QHBoxLayout()
        title=W.QLabel('巡检导航控制台')
        title.setObjectName('title')
        header.addWidget(title)
        header.addStretch()
        self.connected=W.QLabel('○  导航状态未更新')
        header.addWidget(self.connected)
        layout.addLayout(header)

        status=W.QFrame()
        status.setObjectName('status')
        strip=W.QHBoxLayout(status)
        strip.setContentsMargins(12,7,12,7)
        self.state_label=W.QLabel('任务状态：等待连接')
        self.pose_label=W.QLabel('车体坐标：—')
        self.spin_label=W.QLabel('自动自旋：—')
        for label in (self.state_label,self.pose_label,self.spin_label):
            strip.addWidget(label,1)
        layout.addWidget(status)

        split=W.QSplitter()
        split.setHandleWidth(1)
        split.setChildrenCollapsible(False)
        layout.addWidget(split,1)
        left=W.QWidget()
        left_layout=W.QVBoxLayout(left)
        left_layout.setContentsMargins(0,0,14,0)
        scroll=W.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setFrameShape(W.QFrame.NoFrame)
        editor=W.QWidget()
        editor.setObjectName('editor')
        scroll.setWidget(editor)
        left_layout.addWidget(scroll,1)
        ll=W.QVBoxLayout(editor)
        ll.setContentsMargins(0,0,3,0)
        ll.setSpacing(8)
        config_title=W.QLabel('任务配置')
        config_title.setObjectName('section')
        ll.addWidget(config_title)
        form=W.QFormLayout()
        form.setVerticalSpacing(3)
        form.setRowWrapPolicy(W.QFormLayout.DontWrapRows)
        form.setFieldGrowthPolicy(W.QFormLayout.AllNonFixedFieldsGrow)
        ll.addLayout(form)
        self.mode=W.QComboBox()
        for label,mode in (
            ('按列表导航 · 依次执行全部点','test'), ('圆周巡检 · 持续绕选中的点','orbit'),
            ('途经点导航 · 连续通过','through'),
            ('正式决策 · 补给 / 占领','formal'), ('单点导航 · 仅执行选中行','manual'),
            ('自动探索 · 无先验地图','explore'), ('探索到目标 · 逐段建图前往','explore_goal'),
        ):
            self.mode.addItem(label,mode)
        form.addRow('运行方式',self.mode)
        self.execution_scope=W.QLabel()
        self.execution_scope.setTextFormat(QtCore.Qt.PlainText)
        self.execution_scope.setWordWrap(True)
        form.addRow('执行范围',self.execution_scope)
        self.orbit_radius=W.QDoubleSpinBox()
        self.orbit_radius.setDecimals(2)
        self.orbit_radius.setRange(.75,5.)
        self.orbit_radius.setSingleStep(.05)
        self.orbit_radius.setValue(1.)
        self.orbit_radius.setSuffix(' 米')
        self.orbit_radius.setAlignment(QtCore.Qt.AlignCenter)
        self.orbit_radius.setButtonSymbols(W.QAbstractSpinBox.NoButtons)
        self.orbit_radius.setKeyboardTracking(False)
        self.orbit_radius.setAccessibleName('绕行半径')
        self.orbit_radius_minus=W.QPushButton('−')
        self.orbit_radius_minus.setAccessibleName('减小绕行半径')
        self.orbit_radius_minus.clicked.connect(self.orbit_radius.stepDown)
        self.orbit_radius_plus=W.QPushButton('+')
        self.orbit_radius_plus.setAccessibleName('增大绕行半径')
        self.orbit_radius_plus.clicked.connect(self.orbit_radius.stepUp)
        self.radius_field=W.QWidget()
        radius_row=W.QHBoxLayout(self.radius_field)
        radius_row.setContentsMargins(0,0,0,0)
        radius_row.addWidget(self.orbit_radius_minus)
        radius_row.addWidget(self.orbit_radius,1)
        radius_row.addWidget(self.orbit_radius_plus)
        self.radius_label=W.QLabel('绕行半径')
        form.addRow(self.radius_label,self.radius_field)
        self.orbit_radius_hint=W.QLabel()
        self.orbit_radius_hint.setWordWrap(True)
        self.orbit_radius_hint.setObjectName('hint')
        form.addRow(self.orbit_radius_hint)
        self.file=W.QLineEdit();row=W.QHBoxLayout();row.addWidget(self.file);open_button=W.QPushButton('打开');open_button.clicked.connect(self.open_file);row.addWidget(open_button);form.addRow('目标文件',row)
        self.loop=W.QCheckBox('循环巡检');self.loop.setChecked(True);form.addRow(self.loop)
        self.wait=W.QDoubleSpinBox();self.wait.setRange(0,3600);self.wait.setValue(1);self.wait.setSuffix(' 秒')
        self.wait_label=W.QLabel('到点停留');form.addRow(self.wait_label,self.wait)
        self.health=W.QDoubleSpinBox();self.health.setRange(.01,1);self.health.setSingleStep(.05);self.health.setValue(.25);self.health_label=W.QLabel('补给血量阈值');form.addRow(self.health_label,self.health)
        point_header=W.QHBoxLayout()
        point_title=W.QLabel('目标点')
        point_title.setObjectName('section')
        point_header.addWidget(point_title)
        point_header.addStretch()
        point_hint=W.QLabel('双击地图填写坐标')
        point_hint.setObjectName('hint')
        point_header.addWidget(point_hint)
        ll.addSpacing(6)
        ll.addLayout(point_header)
        self.table=W.QTableWidget(0,4)
        self.table.setMinimumHeight(120)
        self.table.setHorizontalHeaderLabels(['点名','x / m','y / m','z / m'])
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        ll.addWidget(self.table,1)
        buttons=W.QHBoxLayout()
        for title,callback in [('添加',self.add_point),('删除',self.remove_point),('上移',lambda:self.move_point(-1)),('下移',lambda:self.move_point(1)),('另存为',self.save_file)]:
            b=W.QPushButton(title)
            b.clicked.connect(callback)
            buttons.addWidget(b)
        ll.addLayout(buttons)

        actions=W.QGridLayout()
        self.start=W.QPushButton('开始 / 继续')
        self.start.setObjectName('start')
        self.start.clicked.connect(lambda:self.control('start'))
        actions.addWidget(self.start,0,0,1,2)
        self.pause=W.QPushButton('暂停')
        self.pause.clicked.connect(lambda:self.control('pause'))
        actions.addWidget(self.pause,0,2)
        self.apply=W.QPushButton('应用配置')
        self.apply.setToolTip('应用当前配置并暂停任务')
        self.apply.clicked.connect(self.apply_config)
        actions.addWidget(self.apply,1,0,1,2)
        self.stop=W.QPushButton('取消任务')
        self.stop.clicked.connect(lambda:self.control('stop'))
        actions.addWidget(self.stop,1,2)
        left_layout.addSpacing(4)
        left_layout.addLayout(actions)
        self.action_feedback=W.QLabel()
        self.action_feedback.setTextFormat(QtCore.Qt.PlainText)
        self.action_feedback.setWordWrap(True)
        self.action_feedback.hide()
        left_layout.addWidget(self.action_feedback)
        safety=W.QHBoxLayout()
        emergency=W.QPushButton('急停 · 停止平移与自旋')
        emergency.setObjectName('emergency')
        emergency.clicked.connect(lambda:self.set_emergency(True))
        safety.addWidget(emergency,2)
        release=W.QPushButton('解除急停')
        release.clicked.connect(lambda:self.set_emergency(False))
        safety.addWidget(release,1)
        left_layout.addSpacing(4)
        left_layout.addLayout(safety)
        split.addWidget(left)

        right=W.QWidget()
        rl=W.QVBoxLayout(right)
        rl.setContentsMargins(14,0,0,0)
        map_header=W.QHBoxLayout()
        map_title=W.QLabel('实时地图')
        map_title.setObjectName('section')
        map_header.addWidget(map_title)
        map_header.addStretch()
        legend=W.QLabel('浅灰障碍  /  深灰可通行  /  近黑未知')
        legend.setObjectName('hint')
        map_header.addWidget(legend)
        fit=W.QPushButton('适应地图')
        fit.clicked.connect(lambda:self.map_view.fit_map())
        map_header.addWidget(fit)
        rl.addLayout(map_header)
        self.map_view=MapView()
        self.map_view.selected.connect(self.map_selected)
        rl.addWidget(self.map_view,1)
        self.target_label=W.QLabel('当前目标：—')
        self.plan_label=W.QLabel('规划路径：等待更新')
        self.goal_distance_label=W.QLabel('到目标直线距离：—')
        self.recovery_label=W.QLabel('底盘状态 · 等待数据')
        self.explore_label=W.QLabel()
        self.explore_label.hide()
        for label in (self.target_label,self.goal_distance_label,self.plan_label,self.recovery_label,self.explore_label):
            label.setWordWrap(True)
            rl.addWidget(label)
        log_title=W.QLabel('运行日志')
        log_title.setObjectName('section')
        rl.addWidget(log_title)
        self.log=W.QTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(90)
        rl.addWidget(self.log)
        split.addWidget(right)
        left.setMinimumWidth(editor.minimumSizeHint().width()+34)
        split.setStretchFactor(1,1)
        split.setSizes([370,800])
        self.mode.currentIndexChanged.connect(self.changed);self.table.itemChanged.connect(self.changed);self.loop.toggled.connect(self.changed);self.wait.valueChanged.connect(self.changed);self.health.valueChanged.connect(self.changed)
        self.table.currentCellChanged.connect(
            lambda row, col, previous_row, previous_col:
            self.changed() if row!=previous_row and self.mode.currentData() in ('manual','explore_goal','orbit') else None)
        self.orbit_radius.valueChanged.connect(self.changed)
        self.changed()
        self.note('地图坐标单位为米。开始会应用当前修改并执行；单独应用配置会暂停任务。地图切换仍通过导航启动参数设置。')
    def note(self,text):self.log.append(time.strftime('%H:%M:%S')+'  '+text)
    def changed(self,*args):
        self.editor_revision+=1
        self.applied=False
        if not self.busy:self.action_feedback.hide()
        mode=self.mode.currentData();self.table.setEnabled(mode!='explore')
        orbit=mode=='orbit'
        through=mode=='through'
        self.loop.setEnabled(mode=='test')
        self.wait.setEnabled(mode=='test')
        for control in (self.loop,self.wait,self.wait_label):
            control.setVisible(mode=='test')
        if mode=='test':
            scope=f'按表格顺序执行全部 {self.table.rowCount()} 个点，选中行仅用于编辑。'
        elif through:
            scope='按表格顺序连续经过各点，最后一行为终点。'
        elif mode in ('manual','explore_goal','orbit'):
            row=self.table.currentRow()
            item=self.table.item(row,0) if row>=0 else None
            name=item.text() if item else '尚未选中目标'
            scope=f'绕选中的圆心巡检（{name}）。' if orbit else f'只执行选中行（{name}）。'
        elif mode=='formal':
            scope='由比赛状态选择目标。'
        else:
            scope='由探索器选择目标。'
        self.execution_scope.setText(scope)
        self.health_label.setVisible(mode=='formal')
        self.health.setVisible(mode=='formal')
        self.health.setEnabled(mode=='formal')
        self.update_orbit_radius_controls()
        try:self.map_view.show_points([] if mode=='explore' else self.points(),
                                      connect=through,
                                      orbit_radius=self.orbit_radius.value() if orbit else None,
                                      orbit_center=self.table.currentRow())
        except ValueError:pass
    def update_orbit_radius_controls(self):
        orbit=self.mode.currentData()=='orbit'
        for widget in (self.radius_field,self.radius_label,self.orbit_radius_hint):
            widget.setVisible(orbit)
        radius=self.orbit_radius.value()
        self.orbit_radius.setEnabled(orbit)
        self.orbit_radius_minus.setEnabled(orbit and radius>self.orbit_radius.minimum())
        self.orbit_radius_plus.setEnabled(orbit and radius<self.orbit_radius.maximum())
        if not orbit:
            hint='选择圆周巡检后可修改半径'
        elif self.applied:
            hint=f'已应用半径 {radius:.2f} 米'
        else:
            hint='可输入 0.75～5.00 米。修改后点击「开始 / 继续」应用'
        self.orbit_radius_hint.setText(hint)
    def points(self):
        points=[];names=set()
        for row in range(self.table.rowCount()):
            cells=[self.table.item(row,c).text().strip() if self.table.item(row,c) else '' for c in range(4)]
            name=cells[0]
            if not re.fullmatch(r'[A-Za-z0-9_]+',name) or name in names:raise ValueError('点名必须唯一，使用字母、数字或下划线')
            try:xyz=[float(v) for v in cells[1:]]
            except ValueError:raise ValueError('坐标必须是数字')
            if not all(math.isfinite(v) for v in xyz):raise ValueError('坐标必须是有限数值')
            points.append((name,*xyz));names.add(name)
        return points
    def selected_center(self,points):
        row=self.table.currentRow()
        if row<0 or row>=len(points):raise ValueError('请在表格中选中一个圆心标记点')
        return [points[row]]
    def add_point(self,checked=False,values=None):
        row=self.table.rowCount();self.table.insertRow(row)
        if values is None:
            existing={self.table.item(i,0).text() for i in range(row) if self.table.item(i,0)};index=row+1
            while f'p{index}' in existing:index+=1
            values=(f'p{index}',0.,0.,0.)
        for c,v in enumerate(values):self.table.setItem(row,c,W.QTableWidgetItem(str(v)))
        self.table.selectRow(row)
    def remove_point(self):
        row=self.table.currentRow()
        if row>=0:self.table.removeRow(row);self.changed()
    def move_point(self,delta):
        row=self.table.currentRow();other=row+delta
        if row<0 or not 0<=other<self.table.rowCount():return
        self.table.blockSignals(True)
        for col in range(4):
            a=self.table.takeItem(row,col);b=self.table.takeItem(other,col);self.table.setItem(row,col,b);self.table.setItem(other,col,a)
        self.table.blockSignals(False);self.table.selectRow(other);self.changed()
    def open_file(self):
        path,_=W.QFileDialog.getOpenFileName(self,'选择目标配置',self.file.text(),'YAML (*.yaml *.yml)')
        if path:self.load_file(path)
    def load_file(self,path):
        try:
            data=yaml.safe_load(Path(path).read_text());formal='nav_plan_node' in data
            params=data['nav_plan_node' if formal else 'nav_to_pose_client']['ros__parameters']
            mode='formal' if formal else 'test'
            if formal:
                points=[(name,*params['waypoints'][name]) for name in ['recovery','occupy','attack','defend']];self.health.setValue(float(params.get('health_threshold',.25)))
            else:
                patrol=params['patrol'];points=[(name,*patrol['points'][name]) for name in patrol['point_names']];self.loop.setChecked(bool(patrol.get('loop',True)));self.wait.setValue(float(patrol.get('wait_seconds',1.)))
                if patrol.get('mode')=='orbit':
                    mode='orbit'
                    radius=float(patrol.get('orbit_radius',1.))
                    if not self.orbit_radius.minimum()<=radius<=self.orbit_radius.maximum():
                        raise ValueError('绕行半径须在 0.75～5 米内')
                    self.orbit_radius.setValue(radius)
                elif patrol.get('mode')=='through':
                    mode='through'
                    if len(points)<2:raise ValueError('请添加至少一个途经点和一个终点')
            if not points or any(len(p)!=4 for p in points):raise ValueError('目标点必须包含 [x,y,z]')
            self.table.setRowCount(0)
            for point in points:self.add_point(values=point)
            if mode=='orbit':self.table.selectRow(0)
            self.points();self.mode.setCurrentIndex(self.mode.findData(mode));self.file.setText(str(Path(path).resolve()));self.changed();self.note('已读取文件；尚未应用到机器人')
        except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError) as exc:self.note('读取失败：'+str(exc))
    def save_file(self):
        try:
            mode=self.mode.currentData()
            if mode=='orbit':self.orbit_radius.interpretText()
            points=self.points()
            if mode in ('explore','explore_goal'):raise ValueError('探索任务使用在线目标，自动探索参数位于 exploration.yaml')
            if not points:raise ValueError('请添加目标点')
            if mode=='through' and len(points)<2:raise ValueError('请添加至少一个途经点和一个终点')
            if mode=='formal':data={'nav_plan_node':{'ros__parameters':{'health_threshold':self.health.value(),'waypoints':{n:[x,y,z] for n,x,y,z in points}}}}
            else:
                if mode=='orbit':points=self.selected_center(points)
                patrol={'point_names':[p[0] for p in points],
                        'points':{n:[x,y,z] for n,x,y,z in points}}
                if mode=='orbit':
                    patrol.update(mode='orbit',orbit_radius=self.orbit_radius.value())
                elif mode=='through':
                    patrol.update(mode='through')
                else:
                    patrol.update(loop=self.loop.isChecked(),wait_seconds=self.wait.value())
                data={'nav_to_pose_client':{'ros__parameters':{'goal.frame_id':'map','patrol':patrol}}}
            path,_=W.QFileDialog.getSaveFileName(self,'保存目标配置',self.file.text() or 'patrol.yaml','YAML (*.yaml)')
            if path:Path(path).write_text(yaml.safe_dump(data,sort_keys=False,allow_unicode=True));self.file.setText(path);self.note('配置已保存到 '+path)
        except (OSError,ValueError) as exc:self.note('保存失败：'+str(exc))
    def report_command(self,text):
        self.action_feedback.setText(text)
        self.action_feedback.setVisible(bool(text))
        if text:self.note(text)

    def set_command_busy(self,busy):
        self.busy=busy
        for button in (self.apply,self.start,self.pause,self.stop):
            button.setEnabled(not busy)

    def request(self,client,request,done):
        if self.busy:self.report_command('正在处理上一条请求');return
        try:
            if not client.service_is_ready():
                self.report_command('导航服务未连接，请确认导航已启动')
                return
            future=client.call_async(request)
        except Exception as exc:
            self.report_command('请求未能发送，请检查导航连接。'+str(exc))
            return
        self.set_command_busy(True)
        self.report_command('正在等待导航服务响应…')
        deadline=time.monotonic()+5
        def poll():
            if future.done():
                timer.stop();timer.deleteLater();self.set_command_busy(False)
                try:done(future.result())
                except Exception as exc:self.report_command('导航服务请求失败。'+str(exc))
            elif time.monotonic()>deadline:
                timer.stop();timer.deleteLater();self.set_command_busy(False)
                future.cancel()
                self.report_command('导航服务响应超时，可以重试')
        timer=QtCore.QTimer(self);timer.timeout.connect(poll);timer.start(30)
    def apply_config(self,checked=False,on_applied=None):
        try:
            mode=self.mode.currentData();points=[] if mode=='explore' else self.points()
            if not points and mode!='explore':raise ValueError('请添加目标点')
            if mode=='through' and len(points)<2:raise ValueError('请添加至少一个途经点和一个终点')
            if mode in ('explore','explore_goal') and 'frontier_explorer' not in self.node.get_node_names():raise ValueError('请以 navigation_mode:=explore 启动导航；该选择不会在线更换地图链路')
            if mode=='explore':points=[]
            if mode=='formal' and {p[0] for p in points}!={'recovery','occupy','attack','defend'}:raise ValueError('正式模式需要 recovery / occupy / attack / defend')
            if mode in ('manual','explore_goal'):
                row=self.table.currentRow()
                if row<0:raise ValueError('请选中一个手动目标')
                points=[points[row]]
                if mode=='manual' and self.map_view.value_at(points[0][1],points[0][2])==-1:
                    raise ValueError('目标尚未观测，请选择“探索到目标”逐段建图前往')
            if mode=='orbit':
                points=self.selected_center(points)
                self.orbit_radius.interpretText()
                client=self.configure_orbit
                req=ConfigureOrbit.Request(frame_id='map',orbit_radius=self.orbit_radius.value())
            else:
                client=self.configure
                req=ConfigurePatrol.Request(mode=mode,frame_id='map',loop=mode!='through' and self.loop.isChecked(),
                                            wait_seconds=0. if mode=='through' else self.wait.value(),
                                            health_threshold=self.health.value())
            for name,x,y,z in points:
                p=Goal();p.goal_frame_id='map';p.goal_x=x;p.goal_y=y;p.goal_z=z;req.points.append(p);req.point_names.append(name)
            def apply_client(_=None):
                if _ is not None and not _.success:self.report_command(_.message);return
                self.request(client,req,applied)
            revision=self.editor_revision
            def applied(res):
                self.applied=res.success and revision==self.editor_revision
                self.update_orbit_radius_controls()
                self.report_command(res.message if self.applied or not res.success else '配置已应用，但表格随后有修改，请重新点击开始或应用')
                if self.applied and on_applied is not None:on_applied()
            if mode=='formal':
                if not self.decision.service_is_ready():raise ValueError('正式决策未启动，请使用 navigation_mode:=prior patrol_mode:=formal 启动导航')
                # Pause the shared client before updating the decision source.
                self.request(self.clients['pause'],Trigger.Request(),lambda res:self.request(self.decision,req,apply_client) if res.success else self.report_command(res.message))
            else:apply_client()
        except ValueError as exc:self.report_command(str(exc))
    def control(self,name):
        if name=='start' and self.mode.currentData()=='orbit':
            self.orbit_radius.interpretText()
        if name=='start' and not self.applied:
            self.apply_config(on_applied=lambda:self.control('start'));return
        self.request(self.clients[name],Trigger.Request(),lambda res:self.report_command(res.message))
    def set_emergency(self,value):
        self.emergency.publish(Bool(data=value));self.note('已发布急停' if value else '已解除急停；不会自动恢复，请点击开始')
    def receive_exploration(self,msg):
        try:
            d=json.loads(msg.data)
            labels={'waiting_client':'等待客户端','waiting_map':'等待 SLAM 地图','waiting_motion':'等待底盘仲裁','waiting_costmap':'等待 Nav2 全局代价地图（未激活或无更新）','waiting_pose':'等待定位',
                'pose_out_of_map':'定位超出地图','inactive':'未启用','paused':'已暂停',
                'waiting_destination':'等待探索目的地','destination_reached':'探索目的地已到达','destination_blocked':'目的地位于障碍中，请修改目标','replanning':'正在换探索目标','navigating':'探索中','no_reachable_frontiers':'当前没有可达的探索前沿'}
            self.explore_label.setText('自动探索：'+labels.get(d['state'],d['state'])+
                f" · 已到达 {d['completed']} 个目标 · 失败 {d['failed']} 个")
            self.explore_label.show()
            if self.mode.currentData() in ('explore','explore_goal') and d.get('goal'):
                points=[('next',*d['goal'],0.)]
                if d.get('destination'):points.append(('destination',*d['destination'],0.))
                self.map_view.show_points(points,connect=False)
        except (ValueError,KeyError,TypeError):pass
    def receive_map(self,msg):self.map_view.show_map(msg)
    def receive_recovery(self,msg):
        try:
            state=json.loads(msg.data)
            labels={'waiting_observations':'观测异常，已停车','waiting_motion':'CAN 通信异常，已停车',
                    'waiting_localization':'定位异常，已停车','waiting_sensors':'等待有效传感器数据','exhausted':'尝试次数已耗尽',
                    'confirming_overlap':'地图安全边界重叠，停车复核','blocked':'未找到已观测的退路，停车等待',
                    'holding_map_overlap':'地图安全边界重叠，停车等待新路径或观测',
                    'rotation_blocked':'旋转空间不足','unknown_robot_cell':'车心所在栅格未知，已停车',
                    'spin':'正在旋转脱困','retreat':'正在向已观测的空闲方向退让','cooldown':'脱困后观察中',
                    'monitoring':'监测中','idle':'待命','inactive':'待命','replanning':'重新规划'}
            self.recovery_label.setText('底盘状态 · '+labels.get(state['state'],state['state'])+
                f" · 已尝试 {state.get('attempts',0)} 次"+(' · '+state['reason'] if state.get('reason') else ''))
        except (ValueError,KeyError,TypeError):pass
    def receive_plan(self,msg):
        if self.current_status is not None and self.current_status.state in ('complete','stopped','ready','emergency','orbit_blocked','through_incomplete'):
            return
        self.plan=msg;self.plan_received=time.monotonic();self.refresh_plan()

    def refresh_plan(self):
        if self.plan is None:
            self.map_view.show_plan([]);self.plan_label.setText('规划路径：等待新路径');return
        msg=self.plan
        if not msg.poses:
            self.map_view.show_plan([]);self.plan_label.setText('规划路径：收到空路径');return
        try:
            if not msg.header.frame_id:raise ValueError('路径缺少坐标系')
            if msg.header.frame_id=='map':c,s,tx,ty=1.,0.,0.,0.
            else:
                t=self.buffer.lookup_transform('map',msg.header.frame_id,Time.from_msg(msg.header.stamp))
                q=t.transform.rotation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                c,s,tx,ty=math.cos(yaw),math.sin(yaw),t.transform.translation.x,t.transform.translation.y
            if any(p.header.frame_id and p.header.frame_id!=msg.header.frame_id for p in msg.poses):
                raise ValueError('路径点坐标系不一致')
            points=[(tx+c*p.pose.position.x-s*p.pose.position.y,ty+s*p.pose.position.x+c*p.pose.position.y) for p in msg.poses]
            if not all(math.isfinite(v) for p in points for v in p):raise ValueError('路径含无效坐标')
            receipt_age=time.monotonic()-self.plan_received
            stamp_age=self.node.get_clock().now().nanoseconds*1e-9-msg.header.stamp.sec-msg.header.stamp.nanosec*1e-9
            stale=receipt_age>2.5 or not -.05<=stamp_age<=2.5
            self.map_view.show_plan(points,stale)
            length=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(points,points[1:]))
            text=f'规划路径：{"已过期（灰色虚线）" if stale else "已更新（实线）"} · 长度 {length:.2f} m'
            if self.current_status is not None and self.current_status.target.goal_frame_id=='map':
                target=self.current_status.target
                gap=math.hypot(points[-1][0]-target.goal_x,points[-1][1]-target.goal_y)
                text+=f' · 末端距目标 {gap:.2f} m'
            self.plan_label.setText(text)
        except Exception as exc:
            self.map_view.show_plan([]);self.plan_label.setText('规划路径：暂不能显示（'+str(exc)+')')

    def receive_status(self,msg):
        self.last_status=time.monotonic()
        key=(msg.mode,msg.target.goal_frame_id,msg.target.goal_x,msg.target.goal_y)
        if key!=self.target_key or msg.state in ('complete','stopped','ready','emergency','orbit_blocked','through_incomplete'):
            self.plan=None;self.map_view.show_plan([]);self.plan_label.setText('规划路径：等待新路径')
        self.target_key=key;self.current_status=msg
        labels={'recovering':'自动脱困 / 重新规划','waiting_observations':'观测异常 / 等待恢复','waiting_mapping':'等待回环地图重建','waiting':'等待目标 / 停留','waiting_server':'等待 Nav2','waiting_motion':'等待 CAN 通信恢复','waiting_localization':'等待定位','sending':'发送目标','executing':'导航中','complete':'已完成','failed':'导航失败','rejected':'目标被拒绝','paused':'已暂停','stopped':'已取消','ready':'配置就绪','emergency':'急停'}
        labels['retrying']='保留目标 / 自动重试'
        labels['checking_orbit']='检查圆弧'
        labels['orbit_blocked']='绕行中断'
        labels['through_incomplete']='仍有途经点未通过'
        self.state_label.setText('任务状态：'+labels.get(msg.state,msg.state))
        self.state_label.setToolTip(msg.message)
        key=(msg.mode,msg.state,msg.point_name,msg.target.goal_x,msg.target.goal_y)
        if key!=self.last_client_state:
            self.last_client_state=key
            if msg.message:self.note(msg.message)
        distance=f'{msg.distance_remaining:.2f} m' if msg.distance_remaining>=0 else '—'
        mode='圆周巡检' if msg.mode=='orbit' else msg.mode
        p=msg.target
        text=f'当前目标：{msg.point_name or "决策目标"}  ({p.goal_x:.2f}, {p.goal_y:.2f})  ·  Nav2 路径剩余 {distance}  ·  {mode}'
        if msg.mode=='orbit' and msg.state in ('executing','orbit_blocked'):
            text+='\n'+msg.message
        elif msg.mode=='through':
            text=f'终点：({p.goal_x:.2f}, {p.goal_y:.2f})  ·  路径剩余 {distance}'
            if msg.point_name:
                label='下一途经点' if msg.point_index+1<msg.point_count else '终点'
                text+=f'\n{label}：{msg.point_name}（{msg.point_index+1}/{msg.point_count}）'
        self.target_label.setText(text)
    def tick(self):
        if rclpy.ok():
            deadline=time.monotonic()+.008
            for _ in range(200):
                rclpy.spin_once(self.node,timeout_sec=0.)
                if time.monotonic()>=deadline:break
    def refresh_pose(self):
        self.refresh_plan()
        self.goal_distance_label.setText('到目标直线距离：—')
        connected=time.monotonic()-self.last_status<2
        self.connected.setText('●  导航状态实时更新' if connected else '○  导航状态未更新')
        try:
            t=self.buffer.lookup_transform('map','base_link',Time());p=t.transform.translation;q=t.transform.rotation
            age=self.node.get_clock().now().nanoseconds*1e-9-t.header.stamp.sec-t.header.stamp.nanosec*1e-9
            if not -.05<=age<.5:raise ValueError('定位数据过期')
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.pose_label.setText(f'车体坐标：{p.x:.2f}, {p.y:.2f} m');self.map_view.show_robot(p.x,p.y,yaw)
            if self.current_status is not None and self.current_status.target.goal_frame_id=='map':
                goal=self.current_status.target;distance=math.hypot(goal.goal_x-p.x,goal.goal_y-p.y)
                self.goal_distance_label.setText(f'到目标直线距离：{distance:.2f} m（按当前定位）')
        except Exception:self.pose_label.setText('车体坐标：定位未就绪')
    def map_selected(self,x,y):
        mode=self.mode.currentData()
        if mode in ('explore','explore_goal','manual'):
            unknown=self.map_view.value_at(x,y)==-1
            if unknown and 'frontier_explorer' in self.node.get_node_names():
                self.mode.setCurrentIndex(self.mode.findData('explore_goal'))
                self.note('未知目的地：点击开始后探索可达前沿，逐段建图靠近目标')
            elif mode=='explore':
                self.mode.setCurrentIndex(self.mode.findData('manual'))
                self.note('已切换为手动目标；点击开始执行标点，在线建图继续。切回自动探索并点击开始可恢复探索')
        row=self.table.currentRow()
        if row<0:self.add_point();row=self.table.currentRow()
        for col,v in [(1,x),(2,y),(3,0.)]:self.table.setItem(row,col,W.QTableWidgetItem(f'{v:.3f}'))
        self.note(f'地图标点：x={x:.3f}, y={y:.3f} m；尚未发送')
    def closeEvent(self,event):
        self.timer.stop();self.status_timer.stop();event.accept()


def main():
    rclpy.init();app=W.QApplication(sys.argv);node=Node('nav_client_ui')
    window=NavigationConsole(node);window.show()
    quit_timer=QtCore.QTimer();quit_timer.timeout.connect(lambda:app.quit() if not rclpy.ok() else None);quit_timer.start(100)
    try:app.exec_()
    finally:window.close();node.destroy_node();rclpy.shutdown() if rclpy.ok() else None

if __name__=='__main__':main()
