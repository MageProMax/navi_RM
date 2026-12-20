"""A clockwise circuit in the middle aisle of the recorded Gazebo replica."""
import math

from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def visual_args(map_dir, output):
    """Frame the whole circuit without changing the normal Gazebo or RViz views."""
    from xml.etree import ElementTree as ET
    import yaml

    world = ET.parse(map_dir / 'simulation' / 'replica.world')
    gui = ET.SubElement(world.find('world'), 'gui')
    camera = ET.SubElement(gui, 'camera', name='center_overview')
    ET.SubElement(camera, 'pose').text = '3.7 -4.6 16 0 1.46 1.5708'
    world.write(output / 'center.world', encoding='utf-8', xml_declaration=True)

    config = yaml.safe_load((map_dir / 'nav_filtered.rviz').read_text())
    manager = config['Visualization Manager']
    manager['Views']['Current'].update({
        'Distance': 14., 'Pitch': 1.54, 'Yaw': 4.7124,
        'Focal Point': {'X': 3.7, 'Y': -2.85, 'Z': 0.}})
    manager['Displays'].append({
        'Class': 'rviz_default_plugins/Path', 'Name': 'Gazebo driven path',
        'Enabled': True, 'Topic': {'Value': '/center_loop/truth_path', 'Depth': 1},
        'Line Style': 'Billboards', 'Line Width': .055, 'Color': '0; 255; 145'})
    (output / 'center.rviz').write_text(yaml.safe_dump(config, sort_keys=False))
    return [f'world:={output / "center.world"}', f'rviz_config_file:={output / "center.rviz"}']


class CenterLoop:
    # Map coordinates in metres. The first three posts form the island.
    POSTS = ((5.05, -3.82, .20), (4.97, -2.50, .22), (5.04, -1.18, .20),
             (2.25, -5.35, .24), (5.72, -6.07, .22))
    ENTRY = (4.15, -5.05)
    ROUTE = (ENTRY, (4.18, -.19), (5.94, -.18), (5.91, -4.97), ENTRY)

    def __init__(self, node, result):
        self.path = Path()
        self.path.header.frame_id = 'map'
        self.trail = node.create_publisher(Path, '/center_loop/truth_path', 1)
        self.track = []
        self.stats = result['center_loop'] = {
            'posts_xyr': self.POSTS, 'trajectory_txyyaw': self.track,
            'post_clearance_m': [math.inf] * len(self.POSTS), 'secondary_scans': 0}
        self.secondary = node.create_subscription(
            LaserScan, '/scan_secondary', self.on_scan, qos_profile_sensor_data)
        self.tracking = False

    def on_scan(self, msg):
        if msg.header.frame_id == 'base_link' and any(math.isfinite(r) for r in msg.ranges):
            self.stats['secondary_scans'] += 1

    def spawn(self, service, wait):
        wait(lambda: self.stats['secondary_scans'] > 2, 30, 'secondary lidar')
        links = []
        for index, (x, y, radius) in enumerate(self.POSTS):
            color = '1 0.32 0.04 1' if index < 3 else '0.98 0.72 0.04 1'
            shape = (f'<geometry><cylinder><radius>{radius}</radius>'
                     '<length>0.48</length></cylinder></geometry>')
            links.append(f'<link name="post_{index}"><pose>{x} {y} 0.24 0 0 0</pose>'
                         f'<collision name="body">{shape}</collision>'
                         f'<visual name="paint">{shape}<material><ambient>{color}</ambient>'
                         f'<diffuse>{color}</diffuse></material></visual></link>')
        req = SpawnEntity.Request(name='center_loop_posts', reference_frame='world')
        req.initial_pose.orientation.w = 1.
        req.xml = ('<sdf version="1.6"><model name="center_loop_posts"><static>true</static>'
                   + ''.join(links) + '</model></sdf>')
        response = service(SpawnEntity, '/spawn_entity', req)
        assert response.success, response.status_message
        self.tracking = True
        print('Center loop obstacles (x, y, radius):', self.POSTS, flush=True)

    def record(self, stamp, xy, yaw):
        if not self.tracking:
            return
        self.track.append([stamp.sec + stamp.nanosec * 1e-9, *xy, yaw])
        if len(self.track) % 5 == 1 and self.trail.get_subscription_count():
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = stamp
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = *xy, .06
            pose.pose.orientation.w = 1.
            self.path.header.stamp = stamp
            self.path.poses.append(pose)
            self.trail.publish(self.path)
        c, s = math.cos(yaw), math.sin(yaw)
        gaps = self.stats['post_clearance_m']
        for i, (x, y, radius) in enumerate(self.POSTS):
            dx, dy = x - xy[0], y - xy[1]
            # Point to oriented chassis rectangle, minus the physical post radius.
            u = max(0., abs(dx*c + dy*s) - .5805/2)
            v = max(0., abs(-dx*s + dy*c) - .5805/2)
            gaps[i] = min(gaps[i], math.hypot(u, v) - radius)

    def finish(self):
        self.tracking = False
        path = [row[1:3] for row in self.track]
        stats = self.stats
        stats['length_m'] = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        stats['elapsed_s'] = self.track[-1][0] - self.track[0][0]
        stats['return_error_m'] = math.dist(path[0], path[-1])
        stats['min_clearance_m'] = min(stats['post_clearance_m'])
        # Close the measured path and verify one clockwise turn around each central post.
        turns = stats['turns'] = []
        for x, y, _ in self.POSTS:
            angles = [math.atan2(py-y, px-x) for px, py in path]
            turns.append(round(sum(math.remainder(b-a, math.tau)
                                   for a, b in zip(angles, angles[1:] + angles[:1])) / math.tau))
        print('Loop:', {k: v for k, v in stats.items() if k != 'trajectory_txyyaw'}, flush=True)
        assert turns[:3] == [-1, -1, -1], turns
        assert stats['return_error_m'] < .35, stats['return_error_m']
        assert stats['min_clearance_m'] > .02, stats['post_clearance_m']

