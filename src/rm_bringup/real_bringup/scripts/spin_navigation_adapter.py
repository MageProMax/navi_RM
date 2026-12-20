#!/usr/bin/env python3
"""Keep MPPI's translation frame non-rotating while the physical base spins."""
import copy
from collections import deque
import math
import time
import json
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped, Polygon, Point32
from nav_msgs.msg import Odometry, Path
from nav2_msgs.msg import Costmap
from rm_interfaces.msg import NavigationStatus
from navigation_recovery import Recovery, RecoveryConfig, Grid, Decision
from robot_geometry import RobotGeometry
from std_msgs.msg import Bool, Float64, String
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformException
from rclpy.time import Time


class SpinNavigationAdapter(Node):
    def __init__(self):
        super().__init__('spin_navigation_adapter')
        self.sim_time = bool(self.get_parameter('use_sim_time').value)
        self.nav_linear_velocity_scale = self.declare_parameter('nav_linear_velocity_scale', 1.0).value
        if not math.isfinite(self.nav_linear_velocity_scale) or self.nav_linear_velocity_scale <= 0.0:
            raise ValueError('nav_linear_velocity_scale must be finite and positive')
        self.approach_time=float(self.declare_parameter('goal_approach_time',0.).value)
        self.approach_accel=float(self.declare_parameter('goal_approach_accel',1.).value)
        self.clearance_time = self.declare_parameter('goal_clearance_time', 0.).value
        if not math.isfinite(self.clearance_time) or self.clearance_time < 0.:
            raise ValueError('goal_clearance_time must be finite and nonnegative')
        self.clearance_points = np.empty((0, 2))
        self.isolated_near = np.empty(0, dtype=bool)
        self.near_scan_history = deque(maxlen=32)
        self.translation_turn_rate = 0.
        if not math.isfinite(self.approach_time) or self.approach_time<0. or not (
                math.isfinite(self.approach_accel) and self.approach_accel>0.):
            raise ValueError('Invalid goal approach limits')
        self.approach_goal=None
        self.approach_active=False
        self.approach_tail_until=-math.inf
        self.previous_output_speed=0.
        self.output_time=self.elapsed_clock()
        self.close_wall_mode=bool(self.declare_parameter('close_wall_mode',False).value)
        self.continuous_spin_enabled = self.declare_parameter('continuous_spin_enabled', False).value
        self.geometry=RobotGeometry(rectangular_spin=self.sim_time or
            self.declare_parameter('rectangular_spin', True).value)
        self.footprint_state=None;self.footprint_time=-math.inf
        if self.close_wall_mode:
            self.footprint_pubs=[self.create_publisher(Polygon,topic,1) for topic in
                                 ('/local_costmap/footprint_request','/global_costmap/footprint_request')]
        self.require_mapping_ready=bool(self.declare_parameter('require_mapping_ready',False).value)
        self.mapping_ready=False;self.mapping_ready_since=math.inf
        if self.require_mapping_ready:
            self.create_subscription(Bool,'/pgo/map_ready',self.mapping_cb,QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.scan_guard = bool(self.declare_parameter('scan_guard', False).value)
        self.require_observation_health=bool(self.declare_parameter('require_observation_health',False).value)
        self.require_transport_ready=bool(self.declare_parameter('require_transport_ready',False).value)
        self.require_tracking_health=bool(self.declare_parameter('require_tracking_health',False).value)
        self.require_registration_health=bool(self.declare_parameter('require_registration_health',False).value)
        self.health={key:(False,-math.inf) for key in ('local','global','transport','tracking','localization')}
        for key,topic in [('local','/local_costmap/observation_current'),('global','/global_costmap/observation_current'),('transport','/can_twist/transport_ready'),('tracking','/fastlio2/tracking_ready'),('localization','/localizer/localization_ready')]:
            self.create_subscription(Bool,topic,lambda msg,k=key:self.health_cb(k,msg),1)
        self.recovery_enabled=bool(self.declare_parameter('recovery.enabled',False).value)
        self.recovery_decision=Decision();self.recovery_announced=False;self.recovery_tick_time=-math.inf
        self.client_status=None;self.client_receipt=-math.inf
        if self.recovery_enabled or self.approach_time:
            self.recovery_buffer=Buffer();self.recovery_listener=TransformListener(self.recovery_buffer,self)
            self.create_subscription(NavigationStatus,'/navigation/client/status',self.client_cb,10)
        if self.recovery_enabled:
            defaults=RecoveryConfig(radius=self.geometry.spin_radius);values={}
            for key,value in defaults.__dict__.items():values[key]=self.declare_parameter('recovery.'+key,value).value
            self.recovery=Recovery(RecoveryConfig(**values))
            self.recovery_grid=None;self.grid_receipt=-math.inf;self.grid_stamp=-math.inf
            self.explorer_state='';self.explorer_receipt=-math.inf
            self.path=[];self.path_receipt=-math.inf;self.path_stamp=-math.inf;self.task_key=None
            self.recovery_active_pub=self.create_publisher(Bool,'/navigation/recovery_active',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
            self.recovery_status_pub=self.create_publisher(String,'/navigation/recovery_status',10)
            self.recovery_active_pub.publish(Bool(data=False));self.last_recovery_state=''
            self.create_subscription(Costmap,'/local_costmap/costmap_raw',self.costmap_cb,1)
            self.create_subscription(String,'/exploration/status',self.explorer_cb,10)
            self.create_subscription(Path,'/plan',self.path_cb,1)
        self.dual_lidar = self.declare_parameter('dual_lidar', False).value
        self.scan_points = []
        self.exploration_yaw=0.;self.exploration_yaw_receipt=-math.inf;self.automatic_spin_active=False
        self.scan_stamp = -math.inf
        if self.dual_lidar:
            self.scans = {}
            if not (self.recovery_enabled or self.approach_time):
                self.recovery_buffer = Buffer()
                self.recovery_listener = TransformListener(self.recovery_buffer, self)
            self.create_subscription(LaserScan, '/scan_secondary',
                                     lambda msg: self.scan_cb(msg, 'secondary'), qos_profile_sensor_data)
        if self.dual_lidar or self.scan_guard or self.recovery_enabled or self.close_wall_mode:
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
            self.create_subscription(Float64,'/navigation/exploration_yaw_rate',self.exploration_yaw_cb,1)
            self.create_subscription(Bool,'/spin_active',lambda m:setattr(self,'automatic_spin_active',m.data),1)
        self.declare_parameter('odom_timeout', 0.25)
        self.declare_parameter('command_timeout', 0.25)
        self.odom_timeout = float(self.get_parameter('odom_timeout').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        if not all(math.isfinite(x) and x > 0 for x in (self.odom_timeout, self.command_timeout)):
            raise ValueError('Timeouts must be finite and positive')
        self.odom_pub = self.create_publisher(Odometry, '/navigation/odom', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.permission_pub = self.create_publisher(Bool, '/spin_motion_permitted', 1)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/fastlio2/lio_odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '/nav_cmd_vel', self.command_cb, 1)
        self.create_subscription(Bool, '/emergency_stop', self.stop_cb, 1)
        self.last_odom = None
        self.odom_receipt = -math.inf
        self.command_receipt = -math.inf
        self.command = Twist()
        self.have_command = False
        self.idle_without_command = True  # Startup idle may permit spin once healthy.
        self.stopped = False
        self.yaw = self.yaw_rate = 0.0
        self.stamp_seconds = 0.0
        self.create_timer(0.02, self.tick)

    def health_cb(self,key,msg):
        self.health[key]=(msg.data,self.elapsed_clock())
        self.recovery_tick_time=-math.inf
        if self.health_fault(self.elapsed_clock()):self.discard_motion()

    def discard_motion(self):
        # Idle can resume after health recovers without replaying a motion command.
        self.idle_without_command = (self.idle_without_command or self.has_idle_command() or
                                     (self.continuous_spin_enabled and self.have_command))
        self.command=Twist();self.have_command=False
        self.exploration_yaw=0.;self.exploration_yaw_receipt=-math.inf

    def has_idle_command(self):
        return self.have_command and all(abs(value) < 1e-9 for value in (
            self.command.linear.x, self.command.linear.y, self.command.angular.z))

    def health_fault(self,now):
        if self.require_transport_ready:
            good,receipt=self.health['transport']
            if not good or not 0<=now-receipt<.25:
                return 'waiting_motion','CAN 发送失败或通信状态过期，已停车'
        for key,required in [('tracking',self.require_tracking_health),('localization',self.require_registration_health)]:
            good,receipt=self.health[key]
            if required and (not good or not 0<=now-receipt<.5):
                return 'waiting_localization','里程计或全局配准不可用，已停车：'+key
        if self.require_observation_health:
            missing=[key for key in ('local','global') if not self.health[key][0] or not 0<=now-self.health[key][1]<1.]
            if missing:
                return 'waiting_observations','代价地图观测未就绪或过期：'+', '.join(missing)
        return None

    def client_cb(self,msg):
        self.client_status=msg;self.client_receipt=self.elapsed_clock()
        if self.approach_time:
            active=msg.active and msg.mode in ('manual','formal','test')
            if self.approach_active and not active:
                # Keep the cap during the upstream smoother's braking tail.
                self.approach_tail_until=self.client_receipt+1.
            self.approach_active=active
            self.approach_goal=self.goal_in_odom(msg.target) if active else None
            if active or msg.mode not in ('manual','formal','test'):
                self.approach_tail_until=-math.inf
        if not self.recovery_enabled:
            return
        if msg.paused or msg.emergency_stop or msg.state in ('stopped','complete'):
            self.recovery.cancel();self.recovery.goal=None;self.recovery.attempts=0
        self.recovery_tick_time=-math.inf
        key=(msg.mode,msg.point_index,msg.target.goal_frame_id,round(msg.target.goal_x,4),round(msg.target.goal_y,4))
        if key!=self.task_key:self.path_receipt=-math.inf;self.task_key=key

    def goal_in_odom(self,goal):
        x,y=goal.goal_x,goal.goal_y
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        if goal.goal_frame_id=='odom':
            return x,y
        try:
            transform=self.recovery_buffer.lookup_transform('odom',goal.goal_frame_id,Time())
        except Exception:
            return None
        stamp=Time.from_msg(transform.header.stamp).nanoseconds
        age=(self.get_clock().now().nanoseconds-stamp)*1e-9
        if stamp and not -.05<=age<=.5:
            return None
        q=transform.transform.rotation
        t=transform.transform.translation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return t.x+math.cos(yaw)*x-math.sin(yaw)*y,t.y+math.sin(yaw)*x+math.cos(yaw)*y

    def limit_goal_approach(self,command,now,override):
        speed=math.hypot(command.linear.x,command.linear.y)
        allowed=speed
        if not override and self.approach_active:
            if self.approach_goal is not None and self.last_odom and 0<=now-self.client_receipt<1.:
                gx,gy=self.approach_goal
                pos=self.last_odom[0].pose.pose.position
                limit=math.hypot(gx-pos.x,gy-pos.y)/self.approach_time
            else:
                # Without a fresh target distance, withhold the navigation speed boost.
                limit=math.hypot(self.command.linear.x,self.command.linear.y)
            dt=max(0.,min(.1,now-self.output_time))
            allowed=min(speed,limit,self.previous_output_speed+self.approach_accel*dt)
            if self.close_wall_mode and self.clearance_time > 0. and speed > 0.:
                cruise_limit = self.directional_cruise_limit(command, speed)
                gradual_braking = self.previous_output_speed - self.approach_accel * dt
                allowed = min(allowed, max(cruise_limit, gradual_braking))
        elif not override and now<self.approach_tail_until:
            allowed=min(speed,self.previous_output_speed)
        if allowed<speed:
            command.linear.x*=allowed/speed
            command.linear.y*=allowed/speed
        # Track what passed every stop/obstacle gate, including immediate zeros.
        self.previous_output_speed=allowed
        self.output_time=now

    def directional_cruise_limit(self, command, speed):
        # All vectors are in the physical body frame. Only look along the
        # current translation; a return across the aisle need not slow travel.
        x, y = self.clearance_points.T
        ux, uy = command.linear.x / speed, command.linear.y / speed
        along = ux*x + uy*y
        lateral = ux*y - uy*x
        across = np.abs(lateral)
        margin = .06
        radius = self.geometry.spin_radius
        width = radius
        if not self.physical_spin(command.angular.z):
            # Half-width perpendicular to the commanded translation.
            width = (abs(uy)*(self.geometry.length/2 + self.geometry.padding) +
                     abs(ux)*(self.geometry.width/2 + self.geometry.padding))
            radius = self.geometry.padded_corner_radius
        radius += margin
        ahead = (along > 0.) & (across < np.where(self.isolated_near, radius, width + margin))
        limit = math.inf
        if np.any(ahead):
            # Keep the original forward lookahead. Across the lateral margin
            # fade the comfort brake so small heading changes by a parallel
            # wall don't toggle between cruise and the minimum speed.
            side = across[ahead]
            distance = along[ahead] - np.sqrt(np.maximum(0., radius**2 - side**2))
            cap = np.maximum(.65, distance/self.clearance_time)
            weight = np.clip((width + margin - side)/margin, 0., 1.)
            # Single echoes retain the whole swept disk and at least half
            # the preview brake even at its outer margin.
            disk_weight = np.clip((radius-side)/margin, 0., 1.)
            weight = np.where(self.isolated_near[ahead], .5*(1.+disk_weight), weight)
            limit = float(np.min(speed - weight*np.maximum(0., speed-cap)))

        rate = self.translation_turn_rate
        if (self.near_scan_history and abs(rate) > 1.e-3 and
                0. <= self.scan_stamp - self.near_scan_history[-1][0] < self.clearance_time):
            # Bearings swept by the upcoming bend in the current body frame.
            # Keep the turn cap for close returns ahead or on the inside of
            # the bend, including returns briefly absent from this scan.
            angle = np.clip(rate*self.clearance_time, -math.pi/2, math.pi/2)
            c, s = math.cos(angle), math.sin(angle)
            end_along = c*along + s*lateral
            end_side = c*lateral - s*along
            inside = (rate*lateral >= 0.) & (rate*end_side <= 0.)
            end_ahead = (end_along > 0.) & (np.abs(end_side) < radius)
            if np.any(self.isolated_near | ((x*x + y*y < 1.) & (ahead | inside | end_ahead))):
                limit = min(limit, self.approach_accel / abs(rate))
        return limit

    def explorer_cb(self,msg):
        try:self.explorer_state=json.loads(msg.data).get('state','');self.explorer_receipt=self.elapsed_clock()
        except (ValueError,TypeError):self.explorer_receipt=-math.inf

    def costmap_cb(self,msg):
        self.grid_receipt=-math.inf
        if msg.header.frame_id!='odom':return
        meta=msg.metadata;q=meta.origin.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        try:self.recovery_grid=Grid(np.asarray(msg.data,dtype=np.uint8).reshape(meta.size_y,meta.size_x),meta.resolution,(meta.origin.position.x,meta.origin.position.y,yaw))
        except (ValueError,OverflowError):return
        self.grid_receipt=self.elapsed_clock();self.grid_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

    def path_cb(self,msg):
        self.path=[];self.path_receipt=-math.inf
        if not msg.poses:return
        try:
            if msg.header.frame_id=='odom':c,s,x,y=1.,0.,0.,0.
            else:
                transform=self.recovery_buffer.lookup_transform('odom',msg.header.frame_id,Time())
                q=transform.transform.rotation;t=transform.transform.translation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c,s,x,y=math.cos(yaw),math.sin(yaw),t.x,t.y
            self.path=[(x+c*p.pose.position.x-s*p.pose.position.y,y+s*p.pose.position.x+c*p.pose.position.y) for p in msg.poses]
            if not all(math.isfinite(v) for p in self.path for v in p):self.path=[];return
            self.path_receipt=self.elapsed_clock();self.path_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        except Exception:return

    def recovery_update(self,now,odom_valid):
        if not self.recovery_enabled:return Decision()
        if 0<=now-self.recovery_tick_time<.1:return self.recovery_decision
        self.recovery_tick_time=now;client=self.client_status
        pose=(self.last_odom[0].pose.pose.position.x,self.last_odom[0].pose.pose.position.y,self.yaw) if self.last_odom else (0.,0.,0.)
        task=client is not None and 0<=now-self.client_receipt<2. and not client.paused and not client.emergency_stop
        if task:
            exploration=client.mode in ('explore','explore_goal') and 0<=now-self.explorer_receipt<2. and self.explorer_state=='no_reachable_frontiers'
            task=(client.state in ('sending','executing','failed','rejected','recovering') or
                  (client.state=='waiting' and client.point_count>0) or exploration)
            # Nav2 can report zero distance when planning has produced no path.
            # Only a geometrically nearby goal suppresses stalled-goal spin;
            # a costmap overlap still needs recovery even beside the goal.
            if client.state=='executing' and self.recovery_grid is not None and self.recovery_grid.sample(pose[0],pose[1])[0]<253:
                goal=self.goal_in_odom(client.target)
                if goal and math.hypot(goal[0]-pose[0],goal[1]-pose[1])<.25:
                    task=False
        ready=not self.stopped and odom_valid and (not self.require_mapping_ready or (self.mapping_ready and now-self.mapping_ready_since>=1.))
        ros_now=self.get_clock().now().nanoseconds*1e-9
        fresh=(0<=now-self.grid_receipt<2. and -.05<=ros_now-self.grid_stamp<2. and -.05<=ros_now-self.scan_stamp<.5)
        valid_path=0<=now-self.path_receipt<2.5 and -.05<=ros_now-self.path_stamp<2.5 and bool(self.path)
        if valid_path:
            valid_path=all(self.recovery_grid.sample(x,y)[0]<253 for x,y in self.path if math.hypot(x-pose[0],y-pose[1])<1.2) if self.recovery_grid else False
        fault=self.health_fault(now)
        if fault:
            self.recovery.cancel()  # Do not count sensor/transport downtime as stalled motion.
            decision=Decision(fault[0],override=True,reason=fault[1])
        else:
            gap = None
            if task and ready and fresh and self.recovery_grid is not None and self.scan_points:
                cost, _ = self.recovery_grid.sample(*pose[:2])
                if cost in (253, 254):
                    gap = min(math.hypot(max(abs(x) - self.geometry.length / 2, 0.),
                                         max(abs(y) - self.geometry.width / 2, 0.))
                              for x, y in self.scan_points)
            near_body = gap is not None and gap <= self.geometry.padding
            decision = self.recovery.tick(
                now, bool(task and ready), self.task_key, pose,
                self.recovery_grid if fresh else None, self.scan_points if fresh else [],
                valid_path, permit_overlap_retreat=not self.close_wall_mode or near_body)
            if task and ready and not fresh:decision=Decision('waiting_sensors',override=True,reason='Recovery requires fresh costmap and laser scan')
            if gap is not None and decision.state in ('confirming_overlap', 'holding_map_overlap'):
                decision.reason = (f'车心栅格代价 {cost}，最近已观测障碍点距矩形车身约 '
                                   f'{gap * 100:.0f} 厘米')
        if decision.active!=self.recovery_announced:
            self.recovery_active_pub.publish(Bool(data=decision.active));self.recovery_announced=decision.active
            # Neither start nor end of recovery may replay the old Nav2 velocity.
            self.command=Twist();self.have_command=False;self.idle_without_command=True
        if decision.state!=self.last_recovery_state:
            self.get_logger().info('Recovery: '+decision.state+' '+decision.reason);self.last_recovery_state=decision.state
        self.recovery_status_pub.publish(String(data=json.dumps({'state':decision.state,'active':decision.active,'reason':decision.reason,'attempts':self.recovery.attempts})))
        self.recovery_decision=decision;return decision

    def mapping_cb(self,msg):
        if msg.data and not self.mapping_ready:
            self.mapping_ready_since=self.elapsed_clock()
            self.idle_without_command=True
        self.mapping_ready=msg.data
        if not msg.data:
            self.command=Twist();self.have_command=False;self.idle_without_command=False
            self.previous_output_speed=0.
            self.cmd_pub.publish(Twist());self.permission_pub.publish(Bool(data=False))

    def elapsed_clock(self):
        return self.get_clock().now().nanoseconds*1e-9 if self.sim_time else time.monotonic()

    def odom_cb(self, msg):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        values = (q.x, q.y, q.z, q.w, p.x, p.y, p.z, stamp)
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link' or not all(
                math.isfinite(v) for v in values) or norm < 1e-6:
            self.odom_receipt = -math.inf
            return
        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        virtual = copy.deepcopy(msg)
        virtual.child_frame_id = 'nav_base_link'
        virtual.pose.pose.orientation.x = virtual.pose.pose.orientation.y = 0.0
        virtual.pose.pose.orientation.z = 0.0
        virtual.pose.pose.orientation.w = 1.0
        virtual.twist.twist = Twist()
        self.yaw_rate = 0.0
        if self.last_odom is not None:
            old, old_stamp, old_yaw = self.last_odom
            dt = stamp - old_stamp
            if dt < 0:
                self.have_command = False
                self.idle_without_command = False
                self.command = Twist()
            if 0.001 <= dt <= self.odom_timeout:
                # Differentiate the axis-centre pose, avoiding the IMU lever arm.
                virtual.twist.twist.linear.x = (p.x-old.pose.pose.position.x)/dt
                virtual.twist.twist.linear.y = (p.y-old.pose.pose.position.y)/dt
                self.yaw_rate = math.atan2(math.sin(yaw-old_yaw), math.cos(yaw-old_yaw))/dt
        self.last_odom = (copy.deepcopy(msg), stamp, yaw)
        self.yaw, self.stamp_seconds = yaw, stamp
        self.odom_receipt = self.elapsed_clock()
        # odom->base_link is LIO-owned. This child cancels only its planar yaw.
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = 'base_link'
        transform.child_frame_id = 'nav_base_link'
        transform.transform.rotation.z = math.sin(-yaw/2)
        transform.transform.rotation.w = math.cos(-yaw/2)
        self.tf.sendTransform(transform)
        self.odom_pub.publish(virtual)

    def command_cb(self, msg):
        if self.stopped or self.health_fault(self.elapsed_clock()):
            self.discard_motion()
            return
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.have_command = False
            self.idle_without_command = False
            return
        self.idle_without_command = False
        now = self.elapsed_clock()
        if self.clearance_time > 0.:
            dt = now - self.command_receipt
            previous, current = self.command.linear, msg.linear
            if (self.have_command and 0. < dt < self.command_timeout and
                    min(math.hypot(previous.x, previous.y), math.hypot(current.x, current.y)) > .05):
                # Navigation translation is expressed in the odom-aligned
                # frame. Chassis rotation alone must not register as a turn.
                delta = math.atan2(previous.x*current.y - previous.y*current.x,
                                   previous.x*current.x + previous.y*current.y)
                weight = -math.expm1(-dt / .16)
                self.translation_turn_rate += weight * (delta/dt - self.translation_turn_rate)
            else:
                self.translation_turn_rate = 0.
        self.command = copy.deepcopy(msg)
        self.command_receipt = now
        self.have_command = True

    def exploration_yaw_cb(self,msg):
        self.exploration_yaw=max(-.4,min(.4,msg.data)) if math.isfinite(msg.data) else 0.
        self.exploration_yaw_receipt=self.elapsed_clock()

    def scan_cb(self, msg, source='primary'):
        if (msg.header.frame_id != 'base_link' or msg.angle_increment <= 0 or
                not all(math.isfinite(v) for v in (msg.angle_min, msg.angle_increment,
                                                    msg.range_min, msg.range_max)) or
                not 0 <= msg.range_min < msg.range_max):
            if self.dual_lidar:
                self.scans.pop(source, None)
            self.scan_stamp = -math.inf
            self.near_scan_history.clear()
            return
        stamp = Time.from_msg(msg.header.stamp)
        points = [(r*math.cos(msg.angle_min+i*msg.angle_increment),
                   r*math.sin(msg.angle_min+i*msg.angle_increment))
                  for i, r in enumerate(msg.ranges)
                  if math.isfinite(r) and msg.range_min <= r < msg.range_max]
        if self.dual_lidar and not points:
            self.scans.pop(source, None)
            self.scan_stamp = -math.inf
            self.near_scan_history.clear()
            return
        if not self.dual_lidar:
            self.scan_stamp = stamp.nanoseconds * 1e-9
            self.scan_points = points
            self.update_clearance(msg)
            return
        # Keep both sets of endpoints for close-wall and spin checks. Never let
        # new primary scans refresh a stale or absent secondary observation.
        self.scans[source] = (stamp, points)
        if len(self.scans) < 2:
            return
        (older, first), (newer, second) = sorted(self.scans.values(), key=lambda v: v[0])
        if (newer - older).nanoseconds > 200_000_000:
            return
        if older != newer and first:
            try:
                tf = self.recovery_buffer.lookup_transform_full(
                    'base_link', newer, 'base_link', older, 'odom')
            except TransformException:
                return
            q, t = tf.transform.rotation, tf.transform.translation
            c, s = 1-2*(q.y*q.y+q.z*q.z), 2*(q.w*q.z+q.x*q.y)
            first = [(c*x-s*y+t.x, s*x+c*y+t.y) for x, y in first]
        self.scan_points = first + second
        self.scan_stamp = older.nanoseconds * 1e-9
        self.update_clearance(msg)

    def update_clearance(self, msg):
        if self.clearance_time > 0.:
            current = np.asarray(self.scan_points).reshape(-1, 2)
            stamp = self.scan_stamp
            if self.near_scan_history and stamp <= self.near_scan_history[-1][0]:
                self.near_scan_history.clear()
            # Some weak returns recur at the same bearing on the chassis.
            # Retain their bearings only for anticipatory speed selection.
            # Hard stops, recovery and the costmap consume fresh measurements.
            while self.near_scan_history and stamp - self.near_scan_history[0][0] > 2.*self.clearance_time:
                self.near_scan_history.popleft()
            previous = [points for _, points, _ in self.near_scan_history]
            self.clearance_points = np.concatenate([current, *previous]) if previous else current
            near = np.hypot(current[:, 0], current[:, 1]) < 1.
            isolated = near.copy()
            # Keep the conservative preview for intermittent single returns.
            # Three adjacent measurements on a surface allow the narrower
            # lateral margin; classify within each acquisition, before history.
            if len(current) >= 3:
                gaps = np.linalg.norm(current - np.roll(current, 1, axis=0), axis=1)
                if self.dual_lidar:
                    # Never join unrelated returns across the two scan boundaries.
                    gaps[0] = math.inf
                    gaps[len(min(self.scans.values(), key=lambda item: item[0])[1])] = math.inf
                if (len(msg.ranges)-1)*msg.angle_increment < 2.*math.pi-2.*msg.angle_increment:
                    gaps[0] = math.inf
                joined = gaps < .12
                middle = joined & np.roll(joined, -1)
                isolated &= ~(middle | np.roll(middle, 1) | np.roll(middle, -1))
            flags = [mask for _, _, mask in self.near_scan_history]
            self.isolated_near = np.concatenate([isolated, *flags]) if flags else isolated
            if np.any(near):
                self.near_scan_history.append((stamp, current[near], isolated[near]))

    @staticmethod
    def guarded_velocity(vx, vy, points, radius):
        # Swept circular envelope, with 0.4 s reaction allowance. This guard
        # uses body-frame returns, independent of map alignment and MPPI costs.
        speed=math.hypot(vx,vy)
        if speed < 1e-9:return vx,vy
        ux,uy=vx/speed,vy/speed
        clearance=math.inf
        for x,y in points:
            along=x*ux+y*uy;across=abs(x*uy-y*ux)
            if along<=0 or across>=radius:continue
            clearance=min(clearance,along-math.sqrt(radius*radius-across*across))
        allowed=min(speed,max(0.,clearance)/.4,math.sqrt(2.*max(0.,clearance)))
        return vx*allowed/speed,vy*allowed/speed

    def stop_cb(self, msg):
        self.stopped = msg.data
        self.idle_without_command = False
        self.have_command = False
        self.command = Twist()
        self.previous_output_speed=0.
        self.cmd_pub.publish(Twist())
        self.permission_pub.publish(Bool(data=False))

    def physical_spin(self, angular_command):
        return self.automatic_spin_active or abs(self.yaw_rate)>.05 or abs(angular_command)>1e-6

    def publish_footprint(self, now, odom_valid, angular_command, require_swept_footprint):
        if not self.close_wall_mode or not odom_valid:
            return
        spinning=require_swept_footprint or self.physical_spin(angular_command)
        state=(spinning,self.yaw)
        if self.footprint_state is not None:
            old_spin,old_yaw=self.footprint_state
            delta=abs(math.atan2(math.sin(self.yaw-old_yaw),math.cos(self.yaw-old_yaw)))
            if old_spin==spinning and (spinning or delta<.005) and 0<=now-self.footprint_time<1.:
                return
        polygon=Polygon()
        polygon.points=[Point32(x=float(x),y=float(y),z=0.) for x,y in
                        self.geometry.footprint(self.yaw,spinning)]
        for publisher in self.footprint_pubs:
            publisher.publish(polygon)
        self.footprint_state=state;self.footprint_time=now

    def tick(self):
        now = self.elapsed_clock()
        ros_now = self.get_clock().now().nanoseconds*1e-9
        stamp_age = ros_now - self.stamp_seconds
        scan_age = ros_now - self.scan_stamp
        scan_valid = -.05 <= scan_age < .5 and bool(self.scan_points)
        odom_valid = (0 <= now-self.odom_receipt < self.odom_timeout and
                      -0.05 <= stamp_age < self.odom_timeout)
        recovery=self.recovery_update(now,odom_valid)
        motion_ready = not self.stopped and odom_valid
        if self.require_mapping_ready:
            motion_ready = motion_ready and self.mapping_ready and now-self.mapping_ready_since>=1.0
        if self.scan_guard or self.dual_lidar:
            motion_ready = motion_ready and scan_valid
        navigation_ready = motion_ready and (
            self.idle_without_command or self.has_idle_command() or
            (self.have_command and 0 <= now-self.command_receipt < self.command_timeout))
        # A missed Nav2 velocity update should zero translation while the adapter
        # keeps sending fresh spin permission and command heartbeats.
        permitted = navigation_ready or (
            motion_ready and self.continuous_spin_enabled and self.have_command)
        yaw = self.yaw + self.yaw_rate*max(0.0, stamp_age)
        c, s = math.cos(yaw), math.sin(yaw)
        effective = Twist()
        if navigation_ready:
            vx = self.nav_linear_velocity_scale * self.command.linear.x
            vy = self.nav_linear_velocity_scale * self.command.linear.y
            effective.linear.x = c*vx + s*vy
            effective.linear.y = -s*vx + c*vy
            effective.angular.z = self.command.angular.z
            if self.scan_guard:
                if 0<=now-self.exploration_yaw_receipt<1.5:
                    effective.angular.z=self.exploration_yaw
                if not self.close_wall_mode:
                    effective.linear.x,effective.linear.y=self.guarded_velocity(
                        effective.linear.x,effective.linear.y,self.scan_points,self.geometry.spin_radius)
        if recovery.override:
            effective = Twist()
            permitted = (self.continuous_spin_enabled and recovery.allow_continuous_spin and
                         motion_ready and scan_valid)
            if recovery.active and motion_ready and scan_valid:
                # Reproject the cached retreat velocity at every command tick.
                vx = c * recovery.vx + s * recovery.vy
                vy = -s * recovery.vx + c * recovery.vy
                radius = self.recovery.config.radius
                if self.close_wall_mode:
                    effective.linear.x, effective.linear.y = vx, vy
                else:
                    effective.linear.x, effective.linear.y = self.guarded_velocity(
                        vx, vy, self.scan_points, radius)
                wants_spin = recovery.state == 'spin' or (
                    recovery.state == 'retreat' and self.continuous_spin_enabled)
                if wants_spin and all(math.hypot(x, y) >= radius for x, y in self.scan_points):
                    permitted = True
                    if not self.continuous_spin_enabled:
                        effective.angular.z = recovery.wz
        if ((self.scan_guard or self.close_wall_mode or recovery.allow_continuous_spin) and
                not self.geometry.spin_clear(self.scan_points, scan_age)):
            permitted = False
            effective.angular.z = 0.
            if self.continuous_spin_enabled and not (recovery.active and recovery.state == 'retreat'):
                effective.linear.x = effective.linear.y = 0.
        if self.close_wall_mode:
            if scan_valid:
                vx, vy = effective.linear.x, effective.linear.y
                if (self.continuous_spin_enabled and permitted) or self.physical_spin(effective.angular.z):
                    effective.linear.x, effective.linear.y = self.guarded_velocity(
                        vx, vy, self.scan_points, self.geometry.spin_radius)
                else:
                    effective.linear.x, effective.linear.y = self.geometry.guarded_velocity(
                        vx, vy, self.scan_points)
            else:
                effective=Twist();permitted=False
        # Final gate also covers exploration yaw and automatic spin permission, even
        # when recovery itself is disabled. Never replay a command after outage.
        if self.health_fault(now) or (self.dual_lidar and not scan_valid):
            effective=Twist();permitted=False
            self.discard_motion()
        if self.approach_time:
            self.limit_goal_approach(effective,now,recovery.override)
        self.publish_footprint(now, odom_valid, effective.angular.z,
                               require_swept_footprint=self.continuous_spin_enabled and motion_ready)
        self.permission_pub.publish(Bool(data=permitted))
        self.cmd_pub.publish(effective)


def main():
    rclpy.init()
    node = SpinNavigationAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
