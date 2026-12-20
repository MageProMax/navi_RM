"""Live dual-MID360 test for the recorded-map replica, using Gazebo ground truth."""
import math

from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2


class DualObstacle:
    # This cylinder lies on the straight segment to GOAL, outside the prior map's walls.
    X, Y, RADIUS = 0.22, -1.56, 0.21
    GOAL = (0.45, -2.95)
    NAME = 'secondary_blind_spot_test'

    def __init__(self, node, result):
        self.stats = result['dual_obstacle'] = {'hits': {}, 'messages': {}, 'min_clearance_m': 100.0}
        self.grids = {}
        self.scans = {}
        self.live = False
        self.tracking = False
        self.track = self.stats['truth_track_xy'] = []
        self.pose = None
        self.samples = self.stats['speed_samples'] = []
        self.stats['speed_columns'] = ['sim_s', 'mppi_mps', 'smoothed_mps', 'guarded_mps']
        self.commands = dict.fromkeys(('/cmd_vel_nav', '/nav_cmd_vel', '/cmd_vel'), 0.)
        self.subs = []
        for topic in self.commands:
            self.subs.append(node.create_subscription(
                Twist, topic, lambda msg, key=topic: self.commands.update(
                    {key: math.hypot(msg.linear.x, msg.linear.y)}), qos_profile_sensor_data))
        for topic, cls in [
                ('/scan', LaserScan), ('/scan_secondary', LaserScan),
                ('/clearing_cloud_secondary', PointCloud2), ('/secondary/livox/lidar', PointCloud2),
                ('/local_costmap/costmap', OccupancyGrid), ('/global_costmap/costmap', OccupancyGrid)]:
            self.subs.append(node.create_subscription(
                cls, topic, lambda msg, key=topic: self.receive(key, msg), qos_profile_sensor_data))

    def truth(self, msg):
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.pose = (pos.x, pos.y, yaw)
        if self.tracking:
            stamp = msg.header.stamp
            self.samples.append([stamp.sec + stamp.nanosec * 1e-9, *self.commands.values()])
            self.track.append([pos.x, pos.y])
            dx, dy = self.X-pos.x, self.Y-pos.y
            # Exact distance from the cylinder to the oriented rectangular chassis.
            x = abs(dx*math.cos(yaw) + dy*math.sin(yaw))
            y = abs(-dx*math.sin(yaw) + dy*math.cos(yaw))
            clearance = math.hypot(max(0., x-.5805/2), max(0., y-.5805/2)) - self.RADIUS
            self.stats['min_clearance_m'] = min(self.stats['min_clearance_m'], clearance)
            if abs(dy) < .12:
                self.stats['passing_x_m'] = pos.x

    def finish(self):
        """Measure fixed gates in simulation time, excluding launch and goal braking."""
        self.tracking = False

        def crossing(y):
            for i, (a, b) in enumerate(zip(self.track, self.track[1:])):
                if a[1] >= y > b[1]:
                    t0, t1 = self.samples[i][0], self.samples[i + 1][0]
                    return t0 + (t1 - t0) * (a[1] - y) / (a[1] - b[1])
            raise AssertionError(f'Robot did not cross y={y}')

        def segment(start, end):
            begin, finish = crossing(start), crossing(end)
            duration = finish - begin
            distance = 0.
            low_speed_time = 0.
            totals = [0., 0., 0.]
            for i, (a, b) in enumerate(zip(self.samples, self.samples[1:])):
                dt = min(b[0], finish) - max(a[0], begin)
                if dt <= 0.:
                    continue
                speed = math.dist(self.track[i], self.track[i + 1]) / (b[0] - a[0])
                distance += dt * speed
                if speed < .25:
                    low_speed_time += dt
                for j, value in enumerate(a[1:]):
                    totals[j] += dt * value
            return dict(time_s=duration, distance_m=distance, mean_mps=distance / duration,
                        below_025_s=low_speed_time, mppi_smoothed_guarded_mps=[v / duration for v in totals])

        self.stats['approach'] = segment(-.50, self.Y + .60)
        self.stats['passage'] = segment(-.50, -2.55)
        self.stats['near'] = segment(self.Y + .60, self.Y - .60)
        print('Passage:', self.stats['passage'], 'Near:', self.stats['near'], flush=True)

    def receive(self, topic, msg):
        if isinstance(msg, OccupancyGrid):
            self.grids[topic] = msg
        elif isinstance(msg, PointCloud2):
            expected = 'base_link' if topic == '/clearing_cloud_secondary' else 'livox_secondary_frame'
            if msg.header.frame_id != expected or not msg.width:
                return
        else:
            if not self.pose or msg.header.frame_id != 'base_link':
                return
            x, y, yaw = self.pose
            hits = 0
            for index, r in enumerate(msg.ranges):
                if not math.isfinite(r):
                    continue
                angle = yaw + msg.angle_min + index * msg.angle_increment
                if math.hypot(x + r*math.cos(angle)-self.X, y + r*math.sin(angle)-self.Y) < self.RADIUS+.06:
                    hits += 1
            if self.live and not self.tracking:
                self.stats['hits'][topic] = self.stats['hits'].get(topic, 0) + hits
            self.scans[topic] = hits
        counts = self.stats['messages']
        counts[topic] = counts.get(topic, 0) + 1

    def lethal(self):
        result = {}
        for topic, grid in self.grids.items():
            info = grid.info
            x = int((self.X-info.origin.position.x)/info.resolution)
            y = int((self.Y-info.origin.position.y)/info.resolution)
            radius = math.ceil((self.RADIUS+.13)/info.resolution)
            assert radius <= x < info.width-radius and radius <= y < info.height-radius
            result[topic] = sum(grid.data[j*info.width+i] == 100
                                for j in range(y-radius, y+radius+1)
                                for i in range(x-radius, x+radius+1))
        return result

    def spawn(self, service, pump, wait):
        wait(lambda: len(self.stats['messages']) == 6 and self.pose, 30, 'both lidars and costmaps')
        before = self.stats['before'] = self.lethal()
        assert len(before) == 2 and not any(before.values()), before
        assert not any(self.scans.values()), self.scans
        shape = f'<geometry><cylinder><radius>{self.RADIUS}</radius><length>0.36</length></cylinder></geometry>'
        req = SpawnEntity.Request(name=self.NAME, reference_frame='world')
        req.initial_pose.position.x = self.X
        req.initial_pose.position.y = self.Y
        req.initial_pose.position.z = 0.18
        req.initial_pose.orientation.w = 1.
        req.xml = (f'<sdf version="1.6"><model name="{self.NAME}"><static>true</static>'
                   f'<link name="body"><collision name="collision">{shape}</collision>'
                   f'<visual name="visual">{shape}</visual></link></model></sdf>')
        response = service(SpawnEntity, '/spawn_entity', req)
        assert response.success, response.status_message
        self.stats['hits'] = {}
        self.live = True
        if self.tracking:
            self.stats['spawn_ack_xy'] = list(self.pose[:2])
            wait(lambda: all(self.lethal().values()), 10, 'both costmaps marked during motion')
            self.stats['marked_in_motion'] = self.lethal()
            print('Cylinder inserted during motion at robot pose:', self.stats['spawn_ack_xy'], flush=True)
            return
        wait(lambda: all(self.lethal().values()) and self.stats['hits'].get('/scan_secondary', 0) > 5
             and '/scan' in self.stats['hits'],
             25, 'secondary-only cylinder marked by Nav2')
        pump(1.)
        self.stats['marked'] = self.lethal()
        print('Cylinder observations:', self.stats, flush=True)
        assert self.stats['hits']['/scan'] == 0 and all(self.stats['marked'].values()), self.stats

    def remove(self, service, wait):
        self.live = False
        response = service(DeleteEntity, '/delete_entity', DeleteEntity.Request(name=self.NAME))
        assert response.success, response.status_message
        wait(lambda: not any(self.lethal().values()), 40, 'both costmaps cleared')
        self.stats['cleared'] = self.lethal()
        self.stats['first_marked'] = self.stats['marked']
        self.stats['first_hits'] = self.stats['hits']

