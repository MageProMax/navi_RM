"""Read-only ROS telemetry cache. The executor never touches Qt objects."""

from collections import deque
from functools import partial
import math
import json
import time
import numpy as np
from geometry_msgs.msg import Twist, PolygonStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2, LaserScan
from std_msgs.msg import Bool, String, UInt8MultiArray
from rm_interfaces.msg import NavigationStatus, OwnPara
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

TOPICS = {
    "description": (String, "/robot_description"),
    "effective": (Twist, "/can_twist/commanded_velocity"),
    "map": (OccupancyGrid, "/map"),
    "global": (OccupancyGrid, "/global_costmap/costmap"),
    "local": (OccupancyGrid, "/local_costmap/costmap"),
    "plan": (Path, "/plan"),
    "localplan": (Path, "/local_plan"),
    "footprint": (PolygonStamped, "/local_costmap/published_footprint"),
    "scan": (LaserScan, "/scan"),
    "scan2": (LaserScan, "/scan_secondary"),
    "primary": (PointCloud2, "/fastlio2/navigation_cloud"),
    "secondary": (PointCloud2, "/secondary/livox/lidar"),
    "clear": (PointCloud2, "/clearing_cloud"),
    "clear2": (PointCloud2, "/clearing_cloud_secondary"),
    "world": (PointCloud2, "/localizer/map_cloud"),
    "odom": (Odometry, "/navigation/odom"),
    "lio": (Odometry, "/fastlio2/lio_odom"),
    "cmd": (Twist, "/cmd_vel"),
    "can": (UInt8MultiArray, "/can_twist/command_frame"),
    "spin": (Bool, "/spin_active"),
    "permit": (Bool, "/spin_motion_permitted"),
    "status": (NavigationStatus, "/navigation/client/status"),
    "hp": (OwnPara, "/own_para"),
    "explore": (String, "/exploration/status"),
    "reg": (String, "/localizer/registration_status"),
    "recovery": (String, "/navigation/recovery_status"),
    "pgo": (String, "/pgo/status"),
    "mapping": (Bool, "/pgo/map_ready"),
}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def cloud_xyz(msg, limit=9000):
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields and fields[k].datatype == 7 for k in "xyz") or not msg.width:
        return np.empty((0, 3))
    dtype = np.dtype(
        dict(
            names=list("xyz"),
            formats=[(">" if msg.is_bigendian else "<") + "f4"] * 3,
            offsets=[fields[k].offset for k in "xyz"],
            itemsize=msg.point_step,
        )
    )
    a = np.ndarray(
        (msg.height, msg.width),
        dtype,
        buffer=msg.data,
        strides=(msg.row_step, msg.point_step),
    ).reshape(-1)
    a = a[:: max(1, math.ceil(len(a) / limit))]
    xyz = np.stack([a[k] for k in "xyz"], 1)
    return xyz[np.isfinite(xyz).all(axis=1)]


class Telemetry:
    def __init__(self, node):
        self.node = node
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.latest = {}
        self.rates = {}
        self.hist = {k: deque(maxlen=60) for k in TOPICS}
        self.params = {}
        self.pending = {}
        self.clients = {
            n: node.create_client(GetParameters, "/" + n + "/get_parameters")
            for n in [
                "can_twist_node",
                "bt_navigator",
                "localizer/localizer_node",
                "spin_navigation_adapter",
            ]
        }
        self.queries = {
            "can_twist_node": ["dry_run", "spin_duration"],
            "bt_navigator": ["default_nav_to_pose_bt_xml"],
            "localizer/localizer_node": ["map_path"],
            "spin_navigation_adapter": ["dual_lidar"],
        }
        self.spin_start = None
        for key, (typ, topic) in TOPICS.items():
            qos = (
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                if key in ("map", "mapping", "description", "pgo")
                else qos_profile_sensor_data
            )
            node.create_subscription(typ, topic, partial(self.store, key), qos)
        node.create_timer(2.0, self.query)

    def query(self):
        for name, client in self.clients.items():
            if not client.service_is_ready():
                for k in self.queries[name]:
                    self.params.pop(k, None)
                continue
            old = self.pending.get(name)
            if old and not old.done():
                old.cancel()
            task = self.pending[name] = client.call_async(
                GetParameters.Request(names=self.queries[name])
            )
            task.add_done_callback(partial(self.got_params, name))

    def got_params(self, name, f):
        if f.cancelled() or f.exception() is not None:
            return
        for k, v in zip(self.queries[name], f.result().values):
            if v.type:
                self.params[k] = parameter_value_to_python(v)

    def store(self, key, msg):
        t = time.monotonic()
        history = self.hist[key]
        history.append(t)
        while len(history) > 2 and history[0] < t - 2:
            history.popleft()
        if len(history) > 1:
            self.rates[key] = (len(history) - 1) / max(t - history[0], 0.001)
        if key == "spin":
            if not msg.data:
                self.spin_start = None
            elif self.spin_start is None:
                self.spin_start = self.clock()
        if key == "can" and len(msg.data) != 8:
            return
        self.latest[key] = (t, msg)

    def clock(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def age(self, k):
        return time.monotonic() - self.latest.get(k, (-math.inf, None))[0]

    def get(self, k, ttl=1.0):
        stamp, m = self.latest.get(k, (-math.inf, None))
        if time.monotonic() - stamp > ttl:
            return None
        if (
            m is not None
            and hasattr(m, "header")
            and k not in ("map", "world")
            and not -0.25 <= self.clock() - seconds(m.header.stamp) <= ttl
        ):
            return None
        return m

    def data(self, k, ttl=1.0):
        msg = self.get(k, ttl)
        return msg.data if msg else None

    def report(self, k):
        try:
            return json.loads(self.data(k, 2.0) or "{}")
        except (TypeError, ValueError):
            return {}

    def tf(self, frame, stamp=None, static=False):
        if frame == "map":
            return (0.0, 0.0, 0.0, 0.0)
        if not frame:
            return None
        try:
            when = Time.from_msg(stamp) if stamp is not None else Time()
            t = self.buffer.lookup_transform("map", frame, when)
        except TransformException:
            if stamp is not None and abs(self.clock() - seconds(stamp)) < 0.25:
                return self.tf(frame)
            return None
        if (
            stamp is None
            and not static
            and not -0.1 <= self.clock() - seconds(t.header.stamp) < 0.6
        ):
            return None
        p = t.transform.translation
        return p.x, p.y, p.z, yaw(t.transform.rotation)

    def xyz(self, msg, xyz):
        if msg.header.frame_id == "map":
            return xyz
        try:
            t = self.buffer.lookup_transform(
                "map", msg.header.frame_id, Time.from_msg(msg.header.stamp)
            )
        except TransformException:
            if abs(self.clock() - seconds(msg.header.stamp)) > 0.25:
                return None
            try:
                t = self.buffer.lookup_transform("map", msg.header.frame_id, Time())
            except TransformException:
                return None
        q = t.transform.rotation
        p = t.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            np.float32,
        )
        return xyz @ rot.T + np.array([p.x, p.y, p.z], np.float32)
