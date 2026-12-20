#!/usr/bin/env python3
"""Project actual returns after compensating scan history into the latest base pose.

A missing angular bin is NaN, never a fabricated clear ray. Accumulation is in
odom so movement does not smear past points in the current robot frame.
"""
from collections import OrderedDict, deque
import json
import math
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, TransformStamped
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from robot_geometry import RobotGeometry
from ground_filter import estimate_ground, floor_return_bias, relative_height


def height_in_band(height, low, high):
    # PointCloud2 stores float32: retain exact physical boundary values despite
    # representation error (e.g. 0.06 becomes 0.0599999987).
    epsilon=np.finfo(np.float32).eps*max(1.,abs(low),abs(high))
    return (height>=low-epsilon)&(height<=high+epsilon)


def project(points, increment, low, high, minimum=.05, maximum=10.):
    ranges = np.full(int(math.ceil(2*math.pi/increment)), np.nan)
    radius = np.hypot(points[:, 0], points[:, 1])
    valid = np.isfinite(points).all(axis=1) & height_in_band(points[:, 2],low,high) & (radius>=minimum) & (radius<maximum)
    selected = points[valid]
    bins = np.floor((np.arctan2(selected[:, 1], selected[:, 0])+math.pi)/increment).astype(int)
    bins = np.clip(bins, 0, len(ranges)-1)
    temporary = np.full(len(ranges), np.inf)
    np.minimum.at(temporary, bins, radius[valid])
    ranges[np.isfinite(temporary)] = temporary[np.isfinite(temporary)]
    return ranges


def confirmed_obstacle_ranges(ranges, points, world, increment, low, high, previous):
    """Confirm isolated low scan hits before inserting them in persistent maps.

    Match in odom; nearby isolated hits need a track across three acquisitions.
    An uncertain first hit leaves its bin unknown, including the space behind it.
    """
    result = ranges.copy()
    radius = np.hypot(points[:, 0], points[:, 1])
    valid = height_in_band(points[:, 2], low, high) & (radius >= .05) & (radius < 10.)
    xyz = world[valid]
    if not len(xyz):
        return result, None
    tree = cKDTree(xyz)
    hits = points[valid]
    bins = np.clip(((np.arctan2(hits[:, 1], hits[:, 0]) + math.pi) / increment).astype(int),
                   0, len(result) - 1)
    nearest = np.abs(radius[valid] - ranges[bins]) < 1e-6
    low_hit = nearest & (hits[:, 2] < low + .07)
    if np.any(low_hit):
        candidates = xyz[low_hit]
        # Close to the chassis, unrelated weak returns can be a full map
        # cell apart even in consecutive scans. Require agreement within one
        # 5 cm cell there. Distant, more sparsely sampled surfaces retain
        # their original tolerance.
        close = radius[valid][low_hit] <= 1.
        tolerance = np.where(close, .05, .10)
        distances, _ = tree.query(candidates, k=3, distance_upper_bound=.10)
        supported = distances[:, 2] <= tolerance
        if previous is not None:
            last, older = previous
            distances, _ = last.query(candidates, distance_upper_bound=.10)
            tracked = distances <= tolerance
            near_tracks = close & tracked & ~supported
            if np.any(near_tracks):
                tracked[near_tracks] = False
                if older is not None:
                    distances, _ = older.query(candidates[near_tracks], distance_upper_bound=.05)
                    tracked[near_tracks] = np.isfinite(distances)
            supported |= tracked
        result[bins[low_hit]] = np.nan
        keep = np.r_[bins[low_hit][supported], bins[nearest & ~low_hit]]
        result[keep] = ranges[keep]
    return result, (tree, previous[0] if previous is not None else None)


def clearing_endpoints(points, origin, plane, increment, low, high,
                       maximum=10., height_margin=.035, stop_margin=.10, bias_profile=None):
    """Measured ray prefixes inside the obstacle band, never missing-bin rays.

    Ground/ceiling returns are clipped where the beam leaves the height band.
    Current obstacles cap clearing in their angular bin and adjacent bins.
    Returned points retain the actual beam direction and are clearing-only.
    """
    if plane is None or not len(points):
        return np.empty((0,3))
    finite=np.isfinite(points).all(axis=1)
    points=points[finite]
    origin=np.asarray(origin,dtype=float)
    h0=origin[2]-origin[:2]@plane[:2]-plane[2]
    lower,upper=low+height_margin,high-height_margin
    if not lower<h0<upper:
        return np.empty((0,3))
    delta=points-origin
    radius=np.hypot(delta[:,0],delta[:,1])
    valid=radius>.05
    points,delta,radius=points[valid],delta[valid],radius[valid]
    if not len(points):
        return np.empty((0,3))
    height=points[:,2]-points[:,:2]@plane[:2]-plane[2]
    # The measured ray is straight. Its corrected height is linear up to
    # the last supported floor cell, then linear with constant correction.
    knee=np.ones(len(points))
    if bias_profile is not None:
        slope,limit,supported=(values[finite][valid] for values in bias_profile[:3])
        offset=bias_profile[3][finite][valid] if len(bias_profile)>3 else 0.
        raw_height=height
        knee=np.minimum(1.,limit/radius)
        bias=slope*knee*radius
        knee_height=h0+knee*(height-h0)-bias
        knee_height-=offset
        height=height-bias-offset
        h0=np.broadcast_to(h0-offset,height.shape)
    else:
        knee_height=height
        h0=np.full_like(height,h0)
    count=int(math.ceil(2*math.pi/increment))
    bins=np.clip(np.floor((np.arctan2(delta[:,1],delta[:,0])+math.pi)/increment).astype(int),0,count-1)
    blockers=np.full(count,np.inf)
    marking_height=height if bias_profile is None else np.where(supported,height,raw_height)
    obstacle=height_in_band(marking_height,low,high)
    np.minimum.at(blockers,bins[obstacle],radius[obstacle])
    blockers=np.minimum(np.minimum(blockers,np.roll(blockers,1)),np.roll(blockers,-1))
    fraction=((h0>lower)&(h0<upper)).astype(float)
    for bound, outside in ((lower,np.less),(upper,np.greater)):
        early=outside(knee_height,bound)&(fraction>0.)
        fraction[early]=knee[early]*(bound-h0[early])/(knee_height[early]-h0[early])
        late=(fraction>0.)&(~early)&(knee_height>=lower)&(knee_height<=upper)&outside(height,bound)
        fraction[late]=knee[late]+(1.-knee[late])*(bound-knee_height[late])/(height[late]-knee_height[late])
        if bias_profile is not None:
            # Beyond the verified patch both height interpretations must
            # support clearing. Preserve the earlier measured-ray cutoff.
            uncertain=(~supported)&outside(raw_height,bound)&(fraction>0.)
            fraction[uncertain]=np.minimum(fraction[uncertain],
                (bound-h0[uncertain])/(raw_height[uncertain]-h0[uncertain]))
    length=np.minimum(np.minimum(radius*fraction,maximum),blockers[bins]-stop_margin)
    valid=length>.05
    delta,radius,bins,length=delta[valid],radius[valid],bins[valid],length[valid]
    if not len(length):
        return np.empty((0,3))
    # Farthest supported ray per bin; do not synthesize angular-bin centres.
    order=np.argsort(length,kind='stable')[::-1]
    _,indices=np.unique(bins[order],return_index=True)
    indices=order[indices]
    return origin+delta[indices]*(length[indices]/radius[indices])[:,None]


def matrix(t):
    q=t.transform.rotation;p=t.transform.translation
    x,y,z,w=q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]),np.array([p.x,p.y,p.z])


def deskew_planar(points, fractions, first_pose, last_pose):
    """Interpolate planar LIO poses and express all returns in the last base frame."""
    r0, t0 = first_pose
    r1, t1 = last_pose
    relative = r1.T @ r0
    weight = 1.0 - fractions
    angle = weight * math.atan2(relative[1, 0], relative[0, 0])
    c, s = np.cos(angle), np.sin(angle)
    x, y, z = points.T
    rotated = np.column_stack((c*x - s*y, s*x + c*y, z))
    return rotated + weight[:, None] * (r1.T @ (t0 - t1))


class AccumulatedScan(Node):
    def __init__(self):
        super().__init__('accumulated_scan')
        self.history=float(self.declare_parameter('history_seconds',1.).value)
        self.input_frame = self.declare_parameter('input_frame', 'base_link').value
        self.cloud_topic=str(self.declare_parameter('cloud_topic','/fastlio2/body_cloud').value)
        self.period=float(self.declare_parameter('publish_period',.2).value)
        self.low=float(self.declare_parameter('min_height',.05).value)
        self.high=float(self.declare_parameter('max_height',1.0).value)
        self.increment=float(self.declare_parameter('angle_increment',math.pi/180).value)
        self.minimum_bins=int(self.declare_parameter('minimum_valid_bins',20).value)
        self.ground_enabled=bool(self.declare_parameter('ground_filter_enabled',True).value)
        self.ground_radius=float(self.declare_parameter('ground_fit_radius',4.).value)
        self.ground_slope=float(self.declare_parameter('ground_max_slope_deg',12.).value)
        self.ground_offset=float(self.declare_parameter('ground_max_offset',.08).value)
        self.ground_threshold=float(self.declare_parameter('ground_distance_threshold',.035).value)
        self.ground_minimum=int(self.declare_parameter('ground_min_points',30).value)
        self.ground_max_age=float(self.declare_parameter('ground_model_max_age',.5).value)
        self.ground_model=None
        self.projection_ground=None
        self.ground_offset_from_chassis=None
        self.ground_state='uninitialized'
        self.ground_status_pub=self.create_publisher(String,'ground_status',1)
        self.clearing_enabled=bool(self.declare_parameter('clearing_enabled',False).value)
        self.clearing_margin=float(self.declare_parameter('clearing_height_margin',.035).value)
        self.clearing_stop=float(self.declare_parameter('clearing_stop_margin',.10).value)
        self.clearing_origin=np.array([
            float(self.declare_parameter('clearing_sensor_x',0.).value),
            float(self.declare_parameter('clearing_sensor_y',.22157).value),
            float(self.declare_parameter('clearing_sensor_z',.33018).value)])
        self.geometry=RobotGeometry(
            length=float(self.declare_parameter('body_length', RobotGeometry.length).value),
            width=float(self.declare_parameter('body_width', RobotGeometry.width).value),
            height=float(self.declare_parameter('body_height',.42).value))
        # Publication cadence is independent of the accumulation window;
        # zero history is valid at 5 Hz as well as at 10 Hz.
        if not (0<=self.history<=2 and 0<self.period<=2. and self.low<self.high and 0<self.increment<.1 and self.minimum_bins>0):
            raise ValueError('Invalid accumulated scan parameters')
        if self.ground_enabled and not (0<self.ground_radius<=10 and 0<self.ground_slope<=15 and
                0<self.ground_offset<=.1 and 0<self.ground_threshold<.1 and
                self.ground_minimum>=10 and 0<=self.ground_max_age<=1):
            raise ValueError('Invalid ground filter parameters')
        if self.clearing_enabled and not (np.isfinite(self.clearing_stop) and
                self.clearing_margin>0 and self.clearing_stop>0 and
                2*self.clearing_margin<self.high-self.low and np.isfinite(self.clearing_origin).all()):
            raise ValueError('Invalid clearing ray parameters')
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.clouds=deque();self.pending=deque(maxlen=10);self.last_stamp=None;self.published=-math.inf
        self.use_cloud_chassis = self.declare_parameter('use_cloud_chassis_transform', False).value
        self.use_lio_ground_reference = self.declare_parameter('use_lio_ground_reference', False).value
        if self.use_lio_ground_reference and not self.ground_enabled:
            raise ValueError('The FAST-LIO ground reference requires ground filtering')
        self.chassis_transforms = OrderedDict()
        self.ground_references = OrderedDict()
        self.lidar_origin_tf = None
        if self.use_cloud_chassis:
            self.lidar_origin_tf = TransformBroadcaster(self)
            self.create_subscription(
                TransformStamped, '/fastlio2/cloud_chassis_transform', self.chassis_transform_cb, 10)
        if self.use_lio_ground_reference:
            self.create_subscription(
                PointStamped, '/fastlio2/ground_reference', self.ground_reference_cb, 10)
        self.pub=self.create_publisher(LaserScan,'scan',qos_profile_sensor_data)
        self.map_scan_pub = (self.create_publisher(LaserScan, 'obstacle_scan', qos_profile_sensor_data)
                             if self.declare_parameter('confirm_low_map_returns', False).value else None)
        if self.map_scan_pub is not None and self.history != 0.:
            raise ValueError('Map return confirmation requires independent, non-accumulated frames')
        self.previous_obstacles = None
        self.clearing_pub=(self.create_publisher(PointCloud2,'clearing_cloud',qos_profile_sensor_data)
                           if self.clearing_enabled else None)
        self.create_subscription(PointCloud2,self.cloud_topic,self.pending.append,qos_profile_sensor_data)
        self.create_timer(.04,self.tick)

    def chassis_transform_cb(self, msg):
        if msg.header.frame_id != 'base_link' or msg.child_frame_id != 'fastlio_chassis':
            return
        q = msg.transform.rotation
        if not math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1., abs_tol=1e-5):
            return
        rotation, translation = matrix(msg)
        if not np.isfinite(translation).all():
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        self.chassis_transforms[stamp] = rotation, translation
        self.chassis_transforms.move_to_end(stamp)
        if len(self.chassis_transforms) > 32:
            self.chassis_transforms.popitem(last=False)

    def ground_reference_cb(self, msg):
        if msg.header.frame_id != 'odom' or not math.isfinite(msg.point.z):
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        self.ground_references[stamp] = msg.point.z
        self.ground_references.move_to_end(stamp)
        if len(self.ground_references) > 32:
            self.ground_references.popitem(last=False)

    def has_frame_references(self, stamp):
        return ((not self.use_cloud_chassis or stamp in self.chassis_transforms) and
                (not self.use_lio_ground_reference or stamp in self.ground_references))

    def publish_lidar_origin(self, header, origin):
        transform = TransformStamped()
        transform.header = header
        transform.child_frame_id = 'lio_scan_origin'
        x, y, z = (float(value) for value in origin)
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        transform.transform.rotation.w = 1.
        self.lidar_origin_tf.sendTransform(transform)

    def body_points(self, msg, stamp):
        # Gazebo samples all rays at one pose. Livox PointCloud2 additionally
        # carries absolute nanoseconds per point, referenced to header.stamp.
        pose = matrix(self.buffer.lookup_transform('odom', 'base_link', stamp))
        raw = point_cloud2.read_points(msg)
        points = np.column_stack([raw[k] for k in ('x', 'y', 'z')]).astype(float)
        valid = np.isfinite(points).all(axis=1)
        if self.input_frame == 'base_link':
            return self.geometry.outside_body(points[valid]), stamp, pose

        rotation, origin = matrix(self.buffer.lookup_transform('base_link', self.input_frame, stamp))
        self.clearing_origin = origin
        valid &= np.sum(points*points, axis=1) >= 0.1**2
        # Reject robot returns at the acquisition pose before deskewing.
        body = points[valid] @ rotation.T + origin
        if 'timestamp' not in raw.dtype.names or not len(body):
            return self.geometry.outside_body(body), stamp, pose

        offsets = raw['timestamp'][valid].astype(float) - stamp.nanoseconds
        if not np.isfinite(offsets).all() or offsets.min() < -1e6 or offsets.max() > 250e6:
            self.get_logger().warning('Invalid Livox timestamp span', throttle_duration_sec=5.)
            return None
        span = int(offsets.max())
        if span <= 0:
            return self.geometry.outside_body(body), stamp, pose
        end = Time(nanoseconds=stamp.nanoseconds + span, clock_type=stamp.clock_type)
        last = matrix(self.buffer.lookup_transform('odom', 'base_link', end))
        outside = self.geometry.outside_body_mask(body)
        points = deskew_planar(body[outside], np.clip(offsets[outside]/span, 0., 1.), pose, last)
        return points, end, last

    def tick(self):
        # TF and cloud travel independently. Retry queued scans rather than
        # extrapolating using the newest transform or silently shifting timestamps.
        while self.pending:
            msg=self.pending[0];stamp=Time.from_msg(msg.header.stamp);seconds=stamp.nanoseconds*1e-9
            if msg.header.frame_id != self.input_frame:
                self.pending.popleft();continue
            now=self.get_clock().now().nanoseconds*1e-9
            if now-seconds>.5 or seconds-now>.05:
                self.pending.popleft();continue
            stamp_ns = stamp.nanoseconds
            if not self.has_frame_references(stamp_ns):
                # A missing reference must not hold a newer, synchronized cloud.
                if any(self.has_frame_references(Time.from_msg(cloud.header.stamp).nanoseconds)
                       for cloud in list(self.pending)[1:]):
                    self.pending.popleft()
                    continue
                return
            chassis = self.chassis_transforms.get(stamp_ns)
            ground_reference = self.ground_references.get(stamp_ns)
            secondary = self.input_frame != 'base_link'
            try:
                if secondary:
                    result = self.body_points(msg, stamp)
                else:
                    r,t=matrix(self.buffer.lookup_transform('odom',msg.header.frame_id,stamp))
            except TransformException:
                return
            self.pending.popleft()
            if secondary:
                if result is None:
                    continue
                points, stamp, (r, t) = result
                seconds = stamp.nanoseconds * 1e-9
            header = Header(stamp=stamp.to_msg(), frame_id='base_link')
            if self.last_stamp is not None and seconds<=self.last_stamp:
                self.clouds.clear();self.published=-math.inf
                self.previous_obstacles = None
                self.ground_model=None
            self.last_stamp=seconds
            tagged=False
            if not secondary:
                fields=('x','y','z')
                tagged=self.clearing_enabled and any(field.name=='livox_tag' for field in msg.fields)
                if tagged:
                    fields+=('livox_tag',)
                raw=point_cloud2.read_points(msg,field_names=fields,skip_nans=True)
                if isinstance(raw,np.ndarray) and raw.dtype.names:
                    points=np.column_stack([raw[name].ravel() for name in fields]).astype(float)
                else:points=np.asarray(list(raw),dtype=float).reshape(-1,len(fields))
                if tagged:
                    # Mid-360 bits 4–5 rate other return noise. Medium-confidence
                    # returns can appear above a dark carpet even on a flat floor.
                    points=points[(points[:,3].astype(np.uint8)&0x30)==0,:3]
            # Filter in each acquisition's body frame BEFORE adding history.
            # Otherwise self returns turn into stationary trails after motion.
            chassis_translation = None
            clearing_origin = self.clearing_origin
            if secondary:
                pass  # body_points filtered before deskew.
            elif chassis is None:
                points = self.geometry.outside_body(points)
            else:
                chassis_rotation, chassis_translation = chassis
                chassis_points = self.geometry.outside_body(
                    (points-chassis_translation)@chassis_rotation)
                points = chassis_points@chassis_rotation.T + chassis_translation
                clearing_origin = chassis_rotation@clearing_origin + chassis_translation
            measured_origin=clearing_origin
            measured_chassis=chassis_translation
            removed_height=0.
            if ground_reference is not None and chassis_translation is not None and r[2,2]>1e-6:
                # FAST-LIO adds chassis displacement since startup to every
                # leveled return. On a flat floor the chassis clearance is
                # fixed. Remove that displacement at acquisition, including
                # from the ray origin, so historical hits use their own pose.
                removed_height=float(r[2]@chassis_translation)/r[2,2]
                shift=np.array([0.,0.,removed_height])
                points[:,2]-=removed_height
                chassis_translation=chassis_translation-shift
                clearing_origin=clearing_origin-shift
            world=points@r.T+t
            profile=None
            bias=None
            if tagged and ground_reference is not None and r[2,2]>1e-6:
                measured=(world[:,2]-ground_reference)/r[2,2]
                profile=floor_return_bias(points,measured,clearing_origin)
                radius=np.hypot(points[:,0]-clearing_origin[0],points[:,1]-clearing_origin[1])
                slope,limit,supported,offset=profile
                bias=np.where(supported,(offset+slope*np.minimum(radius,limit))*r[2,2],0.)
            self.clouds.append((seconds,world,bias))
            while self.clouds and seconds-self.clouds[0][0]>self.history:self.clouds.popleft()
            # Sensor packet times jitter around a 100 ms cadence.
            if seconds-self.published<self.period-min(.005,.02*self.period):continue
            # Wait for a complete history before initializing scan matching.
            if seconds-self.clouds[0][0]<self.history-.15:continue
            joined=np.concatenate([p for _,p,_ in self.clouds]);body=(joined-t)@r
            projection=self.ground_relative(body,points,r,t,seconds,chassis_translation,ground_reference)
            if projection is not None and ground_reference is not None and r[2,2]>1e-6:
                start=0
                for _,cloud,frame_bias in self.clouds:
                    if frame_bias is not None:
                        projection[start:start+len(cloud),2]-=frame_bias/r[2,2]
                    start+=len(cloud)
            self.ground_status_pub.publish(String(data=json.dumps({
                'node':self.get_name(),'state':self.ground_state,'stamp':seconds,
                'model_age':None if self.ground_model is None else seconds-self.ground_model[0],
                'plane':None if self.projection_ground is None else (
                    self.projection_ground+[0.,0.,removed_height]).tolist(),
                'ground_reference_odom_z':ground_reference,
                'removed_chassis_height':removed_height,
                'chassis_height':None if measured_chassis is None else float(measured_chassis[2]),
                'ground_offset_from_chassis':self.ground_offset_from_chassis,
                'input_points':len(points),'min_height':self.low,'max_height':self.high})))
            if projection is None:
                self.previous_obstacles = None
                # Unknown ground height is not permission to slice raw body Z.
                # Withhold observations so existing freshness gates wait and
                # resume automatically once a supported floor is available.
                self.published=seconds
                self.get_logger().warning('Ground estimate unavailable ('+self.ground_state+'); waiting for a supported floor instead of projecting raw Z',throttle_duration_sec=2.)
                continue
            if chassis is not None:
                self.publish_lidar_origin(msg.header, measured_origin)
            if self.clearing_enabled:
                # Fresh returns only: history may still contain an old moving
                # object. Empty clouds replace stale clearing observations.
                ends=clearing_endpoints(points,clearing_origin,self.projection_ground,
                    self.increment,self.low,self.high,height_margin=self.clearing_margin,
                    stop_margin=self.clearing_stop,bias_profile=profile)
                ends[:,2]+=removed_height
                self.clearing_pub.publish(point_cloud2.create_cloud_xyz32(header,ends.tolist()))
            ranges=project(projection,self.increment,self.low,self.high)
            valid_bins=np.count_nonzero(np.isfinite(ranges))
            # Clearing needs a fresh marking observation even for an empty or
            # sparse frame; otherwise Nav2 keeps re-marking its last obstacle.
            if valid_bins<self.minimum_bins and not self.clearing_enabled:continue
            scan=LaserScan();scan.header=header;scan.angle_min=-math.pi
            scan.angle_increment=self.increment;scan.angle_max=-math.pi+(len(ranges)-1)*self.increment
            scan.range_min=.05;scan.range_max=10.;scan.scan_time=self.period
            scan.ranges=ranges.astype(np.float32).tolist();self.pub.publish(scan)
            if self.map_scan_pub is not None:
                previous = self.previous_obstacles if 0 < seconds - self.published <= .25 else None
                confirmed, self.previous_obstacles = confirmed_obstacle_ranges(
                    ranges, projection, joined, self.increment, self.low, self.high, previous)
                scan.ranges = confirmed.astype(np.float32).tolist()
                self.map_scan_pub.publish(scan)
            self.published=seconds

    def ground_relative(self,body,current,r,t,seconds,chassis_translation=None,ground_reference=None):
        self.projection_ground=None
        self.ground_offset_from_chassis=None
        if not self.ground_enabled:
            self.ground_state='disabled'
            return body
        if ground_reference is not None:
            # The calibrated flat-floor datum lives in odom. A new tilt fit
            # from nearby returns can misclassify floor points farther away.
            self.ground_model=(seconds,np.array([0.,0.,1.]),-ground_reference)
        else:
            # Fit in leveled axes at the chassis and cache in odom.
            ground_points = current if chassis_translation is None else current-chassis_translation
            plane=estimate_ground(ground_points,self.ground_radius,self.ground_slope,
                                  self.ground_offset,self.ground_threshold,self.ground_minimum)
            if plane is not None:
                normal=r@np.array([-plane[0],-plane[1],1.])
                origin = t if chassis_translation is None else t + r@chassis_translation
                self.ground_model=(seconds,normal,-plane[2]-normal@origin)
        if self.ground_model is None:
            self.ground_state='missing'
            return None
        stamp,normal,offset=self.ground_model
        if not 0<=seconds-stamp<=self.ground_max_age:
            self.ground_state='expired'
            return None
        local=r.T@normal
        if abs(local[2])<1e-6:
            self.ground_state='invalid_orientation'
            return None
        plane=np.array([-local[0],-local[1],-offset-normal@t])/local[2]
        chassis_offset = plane[2]
        if chassis_translation is not None:
            chassis_offset += plane[:2]@chassis_translation[:2] - chassis_translation[2]
        self.ground_offset_from_chassis = float(chassis_offset)
        if abs(chassis_offset)>self.ground_offset:
            self.ground_state='invalid_offset'
            return None
        self.projection_ground=plane
        self.ground_state='reference' if ground_reference is not None else ('fitted' if stamp==seconds else 'cached')
        return relative_height(body,plane)


def main():
    rclpy.init();node=AccumulatedScan()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
