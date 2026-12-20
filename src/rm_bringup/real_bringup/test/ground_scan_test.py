#!/usr/bin/env python3
"""Exercise actual cloud projection and moving-frame ground cache with ROS messages."""
import math
import copy
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import rclpy
from rclpy.time import Time
from geometry_msgs.msg import PointStamped, TransformStamped
from sensor_msgs.msg import PointField
from sensor_msgs_py.point_cloud2 import create_cloud, create_cloud_xyz32
from std_msgs.msg import Header

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from accumulated_scan import AccumulatedScan, confirmed_obstacle_ranges, project


class GroundScanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node=AccumulatedScan()
        self.node.history=0.;self.node.period=.1;self.node.minimum_bins=1
        self.output=[]
        self.node.pub=SimpleNamespace(publish=self.output.append)

    def tearDown(self):
        self.node.destroy_node()

    def test_cloud_projection_has_wall_without_tilted_ground_arc(self):
        x,y=np.meshgrid(np.linspace(-3,3,41),np.linspace(-3,3,41))
        floor=np.column_stack((x.ravel(),y.ravel(),(.05*x+.01*y).ravel()))
        y=np.linspace(-.8,.8,80)
        wall=np.column_stack((np.full(len(y),1.8),y,.05*1.8+.01*y+.12))
        transform=TransformStamped();transform.transform.rotation.w=1.
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:transform)
        self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.01))
        cloud=create_cloud_xyz32(Header(stamp=Time(seconds=100.).to_msg(),frame_id='base_link'),
                                 np.vstack((floor,wall)))
        self.node.pending.append(cloud);self.node.tick()
        self.assertEqual(len(self.output),1)
        scan=self.output[-1];ranges=np.asarray(scan.ranges);valid=np.isfinite(ranges)
        angles=scan.angle_min+np.arange(len(ranges))*scan.angle_increment
        self.assertGreater(np.count_nonzero(valid),10)
        # Every obstacle endpoint belongs to the true low wall, not a floor arc.
        np.testing.assert_allclose(ranges[valid]*np.cos(angles[valid]),1.8,atol=.02)
        self.assertTrue(np.all(np.isnan(ranges[~valid])))

    def test_cached_floor_moves_in_odom_and_expires(self):
        x,y=np.meshgrid(np.linspace(-3,3,41),np.linspace(-3,3,41))
        floor=np.column_stack((x.ravel(),y.ravel(),(.04*x+.01*y).ravel()))
        self.node.ground_relative(floor,floor,np.eye(3),np.zeros(3),100.)
        self.assertIsNotNone(self.node.ground_model)
        r=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
        t=np.array([.2,.1,0.])
        world=np.array([[2.,1.,.04*2+.01+.12],[-2.,1.,-.04*2+.01+.16]])
        body=(world-t)@r
        normalized=self.node.ground_relative(body,body,r,t,100.2)
        np.testing.assert_allclose(normalized[:,2],[.12,.16],atol=1e-9)
        np.testing.assert_array_equal(normalized[:,:2],body[:,:2])
        expired=self.node.ground_relative(body,body,r,t,100.8)
        self.assertIsNone(expired)
        self.assertEqual(self.node.ground_state,'expired')

    def test_live_height_bounds_in_published_scan(self):
        self.assertEqual((self.node.low,self.node.high),(.05,1.))
        self.node.ground_enabled=False
        transform=TransformStamped();transform.transform.rotation.w=1.
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:transform)
        self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.01))
        points=[[2.,0.,.049],[0.,2.,.05],[-2.,0.,1.],[0.,-2.,1.01]]
        self.node.pending.append(create_cloud_xyz32(
            Header(stamp=Time(seconds=100.).to_msg(),frame_id='base_link'),points))
        self.node.tick()
        self.assertEqual(len(self.output),1)
        ranges=np.asarray(self.output[0].ranges)
        self.assertEqual(np.count_nonzero(np.isfinite(ranges)),2)
        np.testing.assert_allclose(ranges[np.isfinite(ranges)],2.)

    def test_low_map_returns_require_spatial_or_independent_temporal_support(self):
        node = self.node
        node.ground_enabled = False
        raw, mapped = [], []
        node.pub = SimpleNamespace(publish=lambda scan: raw.append(copy.deepcopy(scan)))
        node.map_scan_pub = SimpleNamespace(publish=lambda scan: mapped.append(copy.deepcopy(scan)))
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node.buffer = SimpleNamespace(lookup_transform=lambda *args: pose)
        for seconds, x, expect_single in [(100., 0., False), (100.1, .3, True),
                                           (100.6, .3, False)]:
            node.get_clock = lambda: SimpleNamespace(now=lambda:Time(seconds=seconds+.01))
            pose.transform.translation.x = x
            # One thin object, a wall behind it, three low returns on another
            # bearing, and a tall object. Translate the sensor between frames.
            points = [[2.-x,0.,.05],[3.-x,0.,.4],[-2.-x,0.,.05],
                      [-2.-x,.02,.05],[-2.-x,-.02,.05],[-x,2.,1.]]
            node.pending.append(create_cloud_xyz32(Header(
                stamp=Time(seconds=seconds).to_msg(),frame_id='base_link'),points))
            node.tick()
            b = int(math.pi/node.increment)
            self.assertAlmostEqual(raw[-1].ranges[b],2.-x,places=5)
            self.assertEqual(np.isfinite(mapped[-1].ranges[b]),expect_single)
            if expect_single:
                self.assertAlmostEqual(mapped[-1].ranges[b],2.-x,places=5)
            elsewhere = np.arange(len(raw[-1].ranges)) != b
            np.testing.assert_allclose(np.array(raw[-1].ranges)[elsewhere],
                                       np.array(mapped[-1].ranges)[elsewhere], equal_nan=True)

    def test_near_sparse_returns_require_a_stationary_track(self):
        history = None
        for frame in range(3):
            travel = .075 * frame
            # The first return follows the chassis, the second is a fixed
            # 5 cm object, and the last three sample a small surface.
            points = np.array([[.6, .2, .08], [.1-travel, .65, .05],
                               [-.6, .1, .05], [-.6, .12, .05], [-.6, .14, .05]])
            ranges = project(points, .0087, .05, 1.)
            result, history = confirmed_obstacle_ranges(
                ranges, points, points + [travel, 0., 0.], .0087, .05, 1., history)
            bins = ((np.arctan2(points[:, 1], points[:, 0]) + math.pi) / .0087).astype(int)
            self.assertFalse(np.isfinite(result[bins[0]]))
            self.assertEqual(np.isfinite(result[bins[1]]), frame == 2)
            self.assertTrue(np.isfinite(result[bins[2:]]).all())

    def test_horizontal_odom_reference_ignores_carpet_and_keeps_height_boundaries(self):
        self.node.use_lio_ground_reference=True
        self.node.clearing_enabled=True
        self.node.clearing_pub=SimpleNamespace(publish=lambda _:None)
        transform=TransformStamped()
        transform.transform.rotation.w=1.
        transform.transform.translation.z=.02
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:transform)
        self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.02))
        # In this cloud frame the calibrated floor is at 3.5 cm.
        points=[[8.,0.,.044,0], [2.,-2.,.084,0], [0.,2.,.085,0],
                [-3.,0.,1.035,0], [0.,-2.,1.036,0], [2.,0.,.125,0x10]]
        stamp=Time(seconds=100.).to_msg()
        fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,name in enumerate(('x','y','z'))]
        fields.append(PointField(name='livox_tag',offset=12,datatype=PointField.UINT8,count=1))
        self.node.pending.append(create_cloud(Header(stamp=stamp,frame_id='base_link'),fields,points))
        reference=PointStamped()
        reference.header=Header(stamp=Time(seconds=99.99).to_msg(),frame_id='odom')
        reference.point.z=.055
        self.node.ground_reference_cb(reference)
        self.node.tick()
        self.assertFalse(self.output)
        reference.header.stamp=stamp
        self.node.ground_reference_cb(reference)
        self.node.tick()
        self.assertEqual(self.node.ground_state,'reference')
        np.testing.assert_allclose(self.node.projection_ground,[0.,0.,.035],atol=1e-8)
        ranges=np.asarray(self.output[0].ranges)
        np.testing.assert_allclose(np.sort(ranges[np.isfinite(ranges)]),[2.,3.])

    def test_missing_ground_withholds_slice_but_explicit_disable_is_passthrough(self):
        points=np.array([[2.,1.,.2],[1.,2.,.3]])
        no_floor=self.node.ground_relative(points,points,np.eye(3),np.zeros(3),100.)
        self.assertIsNone(no_floor)
        self.node.ground_enabled=False
        np.testing.assert_array_equal(self.node.ground_relative(
            points,points,np.eye(3),np.zeros(3),100.),points)

    def test_range_dependent_floor_returns_and_real_steps(self):
        self.node.clearing_enabled=True
        self.node.use_lio_ground_reference=True
        self.node.clearing_pub=SimpleNamespace(publish=lambda _:None)
        transform=TransformStamped()
        transform.transform.rotation.w=1.
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:transform)
        self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.02))
        self.node.clearing_origin=np.array([0.,0.,.33])
        radius,angle=np.meshgrid(np.arange(.75,7.,.25),np.linspace(-.4,.4,45))
        floor=np.column_stack(((radius*np.cos(angle)).ravel(),(radius*np.sin(angle)).ravel(),
                               .016*radius.ravel()))
        # A 5 cm step, a 1 m target, and returns just outside both limits.
        angle=np.array([-.3,-.1,.1,.3])
        objects=np.column_stack((5.*np.cos(angle),5.*np.sin(angle),
                                 .016*5.+np.array([.05,1.,.049,1.001])))
        # A separate field of elevated returns lacks any near-ground anchor.
        raised=floor.copy()
        raised[:,:2]*=-1
        raised[:,2]=.055
        isolated=[9.5*np.cos(.2),9.5*np.sin(.2),.055]
        points=np.vstack((floor,objects,raised,isolated))
        fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1)
                for i,n in enumerate(('x','y','z'))]
        fields.append(PointField(name='livox_tag',offset=12,datatype=PointField.UINT8,count=1))
        header=Header(stamp=Time(seconds=100.).to_msg(),frame_id='base_link')
        ref=PointStamped(header=Header(stamp=header.stamp,frame_id='odom'))
        self.node.ground_reference_cb(ref)
        self.node.pending.append(create_cloud(header,fields,[(*point,0) for point in points]))
        self.node.tick()
        scan=self.output[-1]
        ranges=np.array(scan.ranges)
        angles=scan.angle_min+np.arange(len(ranges))*scan.angle_increment
        forward=ranges[np.isfinite(ranges)&(np.abs(angles)<1.)]
        np.testing.assert_allclose(np.sort(forward),[5.,5.,9.5],atol=1e-5)
        self.assertGreater(np.count_nonzero(np.isfinite(ranges)&(np.abs(angles)>2.)),10)

    def test_flat_chassis_displacement_is_removed_at_acquisition(self):
        self.node.history=.25
        self.node.use_cloud_chassis=True
        self.node.use_lio_ground_reference=True
        self.node.clearing_enabled=True
        clears=[]
        self.node.clearing_pub=SimpleNamespace(publish=clears.append)
        origins=[]
        self.node.publish_lidar_origin=lambda header,origin:origins.append(origin)
        self.node.clearing_origin=np.array([0.,0.,.33])
        transform=TransformStamped()
        transform.transform.rotation.w=1.
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:transform)
        for t,z,target in [(100.,.09,[2.,0.,.05]),(100.2,-.06,[0.,3.,1.])]:
            stamp=Time(seconds=t).to_msg()
            header=Header(stamp=stamp,frame_id='base_link')
            self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=t+.01))
            chassis=TransformStamped(header=header,child_frame_id='fastlio_chassis')
            chassis.transform.rotation.w=1.
            chassis.transform.translation.z=z
            self.node.chassis_transform_cb(chassis)
            self.node.ground_reference_cb(PointStamped(header=Header(stamp=stamp,frame_id='odom')))
            points=np.array([target,[-4.,0.,.008],[0.,-2.,1.02]])
            points[:,2]+=z
            self.node.pending.append(create_cloud_xyz32(header,points))
            self.node.tick()
        ranges=np.array(self.output[-1].ranges)
        np.testing.assert_allclose(np.sort(ranges[np.isfinite(ranges)]),[2.,3.])
        np.testing.assert_allclose(origins[-1],[0.,0.,.27])
        from sensor_msgs_py.point_cloud2 import read_points
        ends=read_points(clears[-1],field_names=('x','y','z'))
        floor_ray=ends[ends['x'] < 0.]
        np.testing.assert_allclose(floor_ray['z'],.085-.06,atol=1e-6)

    def test_rocking_chassis_with_tagged_floor_and_isolated_step(self):
        self.node.use_lio_ground_reference=True
        self.node.clearing_enabled=True
        self.node.clearing_pub=SimpleNamespace(publish=lambda _:None)
        self.node.clearing_origin=np.array([0.,0.,.33])
        tf=TransformStamped()
        tf.transform.rotation.w=1.
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:tf)
        fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
                for i,k in enumerate(('x','y','z'))]
        fields.append(PointField(name='livox_tag',offset=12,datatype=PointField.UINT8,count=1))
        r,a=np.meshgrid(np.arange(.55,4.95,.1),np.linspace(-.65,.65,85))
        xy=np.column_stack(((r*np.cos(a)).ravel(),(r*np.sin(a)).ravel()))
        angles=np.array([-.45,-.18,.18,.45])
        targets=np.column_stack((3.*np.cos(angles),3.*np.sin(angles)))
        for t,sign in [(100.,1.),(100.2,-1.)]:
            self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=t+.01))
            stamp=Time(seconds=t).to_msg()
            self.node.ground_reference_cb(PointStamped(header=Header(stamp=stamp,frame_id='odom')))
            def measured_height(xy):
                return sign*(.052*xy[:,0]-.014*xy[:,1]-.012)
            floor=np.column_stack((xy,measured_height(xy)))
            objects=np.column_stack((targets,measured_height(targets)+[.05,.049,1.001,1.]))
            points=np.vstack((floor,objects,[0.,-6.,.05]))
            self.node.pending.append(create_cloud(Header(stamp=stamp,frame_id='base_link'),
                                                   fields,[(*p,0) for p in points]))
            self.node.tick()
            scan=self.output[-1]
            ranges=np.array(scan.ranges)
            np.testing.assert_allclose(np.sort(ranges[np.isfinite(ranges)]),[3.,3.,6.],atol=1e-5)
            bins=np.floor((angles[[0,3]]-scan.angle_min)/scan.angle_increment).astype(int)
            self.assertTrue(np.all(np.isfinite(ranges[bins])))

    def test_distant_outdoor_floor_and_recovery_after_ground_loss(self):
        x,y=np.meshgrid(np.linspace(2.,4.,31),np.linspace(-1.5,1.5,31))
        floor=np.column_stack((x.ravel(),y.ravel(),(.04*x).ravel()))
        obstacle=np.array([[2.,0.,.04*2+.12]])
        transform=TransformStamped();transform.transform.rotation.w=1.
        self.node.buffer=SimpleNamespace(lookup_transform=lambda *args:transform)
        def feed(points,seconds):
            self.node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=seconds+.01))
            self.node.pending.append(create_cloud_xyz32(
                Header(stamp=Time(seconds=seconds).to_msg(),frame_id='base_link'),points))
            self.node.tick()
        feed(np.vstack((floor,obstacle)),100.)
        self.assertEqual(len(self.output),1)
        # Distant ground is above raw Z=5 cm, but must not mark a ground arc.
        self.assertEqual(np.count_nonzero(np.isfinite(self.output[-1].ranges)),1)
        feed([[2.,0.,.2]],101.)
        self.assertEqual(len(self.output),1,'Untrusted raw-Z slice was published after floor cache expired')
        feed(np.vstack((floor,obstacle)),101.2)
        self.assertEqual(len(self.output),2,'Valid ground did not automatically restore observations')


if __name__=='__main__':
    unittest.main()
