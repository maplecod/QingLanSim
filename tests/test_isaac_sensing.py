"""纯离线测试。数值测试需 NumPy，消息替身不代替目标机上的物理和渲染验证。"""
import math
from types import SimpleNamespace as NS
from unittest import TestCase, skipIf
from unittest.mock import patch

from fleet.assemble import ROOT, vehicle_model
from fleet.articulation import joint_table
from fleet.profiles import NEW, LEGS, load
from fleet.sensors import load_config
from isaac import sensing
from isaac import rtx
from isaac.vehicles import quat
from qinglan_io.channels import ground
from qinglan_rover import build, configure

try:
    import numpy as np
except ImportError:
    np = None


class SensorSpecs(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config(ROOT/'config/car.toml')
        cls.models = {'ql_'+k:vehicle_model(k) for k in ('car','quad','plane')}
        cls.heads = {h.name:h for h in sensing.devices(cls.models,cls.cfg)}

    def test_sensor_sources(self):
        for name in ('front','rear'):
            lidar = self.heads['lidar_'+name]
            self.assertEqual(lidar.topic,'/car/lidar/'+name)
            self.assertEqual(lidar.kind,'lidar')
            self.assertEqual(self.heads['radar_'+name].kind,'mmwave')
        self.assertEqual(self.heads['camera_front'].frame,'camera_front_optical')
        self.assertEqual(self.heads['landing_camera'].topic,'/quad/landing')
        self.assertEqual(self.heads['gimbal_camera'].path,'/World/ql_plane/gimbal_pitch_link/gimbal_camera')
        self.assertEqual(self.heads['gimbal_camera'].topic,'/plane/gimbal')

    def test_time(self):
        gate=sensing.Gate(10)
        self.assertEqual([gate.due(t) for t in [0.,0.,.01,.1,.135,.31,.31,.0,.01]],
                         [True,False,False,True,False,True,False,True,False])
        with self.assertRaises(ValueError):
            gate.due(float('nan'))

    def test_intrinsics(self):
        w,h,fx,cx,cy=sensing.intrinsics(self.heads['landing_camera'].sdf.find('camera'))
        self.assertEqual((w,h,cx,cy),(960,720,479.5,359.5))
        self.assertAlmostEqual(2*math.degrees(math.atan(.5*w/fx)),88.)

    @skipIf(np is None,'需要 NumPy')
    def test_quad_ground(self):
        # 传感器局部 +X 指向世界 -Z，中心应读到 2 m，中心点的雷达系 z 约为 0。
        beams=sensing.Rays(self.heads['lidar_down'])
        self.assertEqual((beams.width,beams.height),(145,25))
        beams.noise=0.
        matrix=np.array([[0.,0.,-1.,0.],[0.,1.,0.,0.],[1.,0.,0.,0.],[3.,2.,2.,1.]])
        def cast(o,d,limit,both):
            self.assertTrue(both)
            self.assertAlmostEqual(math.hypot(*d),1.)
            return dict(hit=True,distance=-o[2]/d[2],rigidBody='/World/ql_car/base_link')
        r,p=beams.sample(matrix,cast,lambda *v:v)
        self.assertAlmostEqual(r.reshape(25,145)[12,72],2.)
        np.testing.assert_allclose(p[12,72],[2.,0.,0.],atol=1e-8)
        self.assertTrue(np.all(p[:,:,0]>1.999))

    @skipIf(np is None,'需要 NumPy')
    def test_occluded_returns(self):
        beams=sensing.Rays(self.heads['lidar_front'])
        beams.noise=0.
        hits=[dict(hit=True,distance=1.,collision='/World/ql_car/shape'),
              dict(hit=True,distance=1.,rigidBody='/World/ql_car/base_link'),
              dict(hit=True,distance=.05),dict(hit=False),dict(hit=True,distance=31.),
              dict(hit=True,distance=3.,rigidBody='/World/ql_car2/base_link')]
        stream=iter(hits)
        ranges,xyz=beams.sample(np.eye(4),lambda *a:next(stream,{'hit':False}),lambda *v:v)
        self.assertTrue(np.isinf(ranges[:5]).all())
        self.assertTrue(np.isnan(xyz[0,:5]).all())
        self.assertEqual(ranges[5],3.)
        self.assertEqual(np.isfinite(ranges).sum(),1)
        self.assertEqual(xyz.shape,(1,541,3))

    @skipIf(np is None,'需要 NumPy')
    def test_video(self):
        cam=sensing.Video.__new__(sensing.Video)
        cam.w,cam.h,cam.lo,cam.hi,cam.misses=3,2,.1,10.,0
        cam.rgb=NS(get_data=lambda:None)
        cam.depth=NS(get_data=lambda:{'data':np.array([[[0],[1],[11]],[[np.inf],[3],[4]]])})
        self.assertIsNone(cam.read())
        cam.rgb=NS(get_data=lambda:np.full((2,3,4),10,np.uint8))
        img,depth=cam.read()
        self.assertEqual(img.shape,(2,3,3))
        self.assertEqual(depth.shape,(2,3))
        self.assertEqual(np.isnan(depth).sum(),3)
        self.assertEqual(cam.misses,0)

    def _pipeline(self, models, config, times=(1.25, 1.25)):
        # 从 SDF 建立传感器，发布模拟 PhysX 地图与相机的一帧，检查消息布局和时间戳。
        def header():
            return NS(header=NS())
        def tf():
            msg=header()
            msg.transform=NS(translation=NS(),rotation=NS())
            return msg
        def imu():
            return NS(header=NS(),orientation=NS(),linear_acceleration=NS(),angular_velocity=NS())
        class Field(NS):
            FLOAT32=7
        modules={
            'omni.physx':NS(get_physx_scene_query_interface=lambda:NS(
                raycast_closest=lambda *a:dict(hit=True,distance=2.0,collision='/World/map'))),
            'rclpy.qos':NS(QoSProfile=NS,DurabilityPolicy=NS(TRANSIENT_LOCAL=1),qos_profile_sensor_data=2),
            'tf2_msgs.msg':NS(TFMessage=NS),'geometry_msgs.msg':NS(TransformStamped=tf),
            'sensor_msgs.msg':NS(Imu=imu,LaserScan=header,PointCloud2=header,CameraInfo=header,
                                 Image=header,PointField=Field),
            'builtin_interfaces.msg':NS(Time=NS),'carb':NS(Float3=lambda *v:v),
            'pxr':NS(UsdGeom=NS(XformCache=lambda:NS(GetLocalToWorldTransform=lambda p:np.eye(4))))}
        received={}
        def topic(cls, name, qos):
            received[name]=[]
            return NS(publish=received[name].append,get_subscription_count=lambda:1)
        stage=NS(GetPrimAtPath=lambda path:NS(IsValid=lambda:True,GetTypeName=lambda:'Camera'))
        fake=NS(w=3,h=2,f=3.,cx=1.,cy=.5,lo=.1,hi=10.,close=lambda:None,
                read=lambda:(np.full((2,3,3),127,np.uint8),np.full((2,3),1.,'<f4')))
        pose=((0.,0.,1.),(1.,0.,0.,0.))
        with (patch.dict('sys.modules',modules), patch.object(sensing,'Video',return_value=fake),
              patch.object(sensing,'body_pose',return_value=pose)):
            driver=sensing.Sensors(NS(create_publisher=topic),stage,models,config)
            for t in times:
                driver.tick(t)
            driver.close()
        return received

    def test_imu_differences_and_reset(self):
        sensor=sensing.Inertial()
        # 非等间距、速度变化并绕 Z 匀速旋转，中心帧方向为正 Y。
        for t in (.0,.02,.05):
            q=quat(0.,0.,math.pi/2+1.4*(t-.02))
            if t==.05:
                q=tuple(-v for v in q)
            sample=sensor.push(t,(t*t,0.,3.),q)
        t,orientation,omega,specific=sample
        self.assertEqual(t,.02)
        self.assertEqual(orientation,quat(0.,0.,math.pi/2))
        self.assertAlmostEqual(omega[2],1.4)
        for v,expected in zip(specific,(0.,-2.,9.80665)):
            self.assertAlmostEqual(v,expected)
        self.assertIsNone(sensor.push(.05,(0.,)*3,q))
        self.assertIsNone(sensor.push(1.,(0.,)*3,q))
        self.assertIsNone(sensor.push(0.,(0.,)*3,q))
        self.assertIsNone(sensor.push(.02,(0.,0.,-.5*9.80665*.02**2),q))
        freefall=sensor.push(.04,(0.,0.,-.5*9.80665*.04**2),q)
        self.assertAlmostEqual(math.hypot(*freefall[-1]),0.)

    @skipIf(np is None,'需要 NumPy')
    def test_platform_sensor_channels(self):
        for kind in NEW:
            with self.subTest(kind=kind):
                cfg=load(kind)
                models={'ql_'+kind:vehicle_model(kind)}
                received=self._pipeline(models,cfg,(1.25,1.27,1.27,1.29))
                joints=[j['name'] for j in joint_table(kind)] if kind in LEGS else []
                expected={c.topic:c.frame for c in ground(kind,cfg,joints=joints)
                          if c.group in ('sensor','raw')}
                self.assertEqual(set(received)-{'/tf','/tf_static'},set(expected))
                for topic,frame in expected.items():
                    self.assertEqual(received[topic][0].header.frame_id,frame,topic)
                imu,=received['/'+kind+'/imu']
                self.assertEqual(imu.header.stamp.nanosec,270000000)
                self.assertEqual(imu.orientation.w,1.)
                self.assertAlmostEqual(imu.linear_acceleration.z,9.80665)
                self.assertEqual(imu.angular_velocity.z,0.)
                self.assertEqual({d.name for d in rtx.selected(models,None,['all'])},
                                 {s['name'] for s in cfg['sensors'] if s['kind'] in ('lidar','mmwave')})
                with self.assertRaises(ValueError):
                    list(sensing.devices(models,self.cfg))

    @skipIf(np is None,'需要 NumPy')
    def test_cart_pipeline(self):
        received = self._pipeline({'ql_car':self.models['ql_car']}, self.cfg, (1.25, 1.27, 1.29))
        self.assertEqual(len(received['/car/lidar/top/scan']),1)
        self.assertEqual(len(received['/car/lidar/top/scan'][0].ranges),720)
        self.assertEqual(received['/car/lidar/top/points'][0].width,1082)
        radar=received['/car/radar/front/detections'][0]
        self.assertGreater(radar.width,0)
        self.assertEqual(radar.header.stamp.nanosec,250000000)
        self.assertEqual(len(received['/car/camera/front/image'][0].data),18)
        self.assertEqual(len(received['/car/camera/front/points'][0].data),72)
        self.assertEqual(received['/car/camera/front/points'][0].header.frame_id,'camera_front_optical')
        imu = received['/car/imu'][0]
        self.assertEqual(imu.header.frame_id, 'base_link')
        self.assertEqual(imu.header.stamp.nanosec, 270000000)
        self.assertAlmostEqual(imu.linear_acceleration.z, 9.80665)

    @skipIf(np is None,'需要 NumPy')
    def test_rover_pipeline(self):
        for filename in ('rover.toml', 'multi.toml'):
            with self.subTest(filename=filename):
                cfg = configure.load_config(ROOT/'config'/filename)
                model = configure.model(cfg)
                models = {model.get('name'): model}
                received = self._pipeline(models, cfg, (1.25, 1.27, 1.29))
                # 时钟和里程计由主循环和底盘驱动另行提供。
                _, rows = build.interfaces(cfg)
                expected = {row['topic']:row['frame'] for row in rows
                            if row['topic'] not in ('/clock', '/rover/odom')}
                self.assertEqual(set(received)-{'/tf', '/tf_static'}, set(expected))
                for topic, frame in expected.items():
                    self.assertGreaterEqual(len(received[topic]), 1, topic)
                    msg = received[topic][0]
                    self.assertEqual(msg.header.frame_id, frame)
                    if topic.endswith('/imu'):
                        self.assertEqual(len(received[topic]), 1)
                        self.assertEqual(msg.header.stamp.nanosec, 270000000)
                        self.assertAlmostEqual(msg.linear_acceleration.z, 9.80665)
                    else:
                        self.assertEqual((msg.header.stamp.sec,msg.header.stamp.nanosec), (1,250000000))
                self.assertFalse(received['/tf'])
                tf = received['/tf_static'][0].transforms
                self.assertEqual({item.child_frame_id for item in tf},
                                 {s['frame'] for s in cfg['sensors']} |
                                 {s['optical'] for s in cfg['sensors'] if s['kind']=='depth'})
                for side in ('front', 'rear'):
                    self.assertGreater(received[f'/rover/radar/{side}/detections'][0].width, 0)
                points = received['/rover/lidar/top/points'][0]
                self.assertEqual(points.width, 720)
                if filename == 'rover.toml':
                    self.assertEqual(len(received['/rover/lidar/top/scan'][0].ranges), 720)
                else:
                    self.assertEqual(points.height, 16)
                    self.assertNotIn('/rover/lidar/top/scan', received)

    @skipIf(np is None,'需要 NumPy')
    def test_rover_custom_rtx(self):
        cfg = configure.load_config(ROOT/'config/rover.toml')
        cfg['vehicle']['name'] = 'laboratory_rover'
        cfg['sensors'][0]['topic'] = '/lab/lidar'
        models = {'laboratory_rover':configure.model(cfg)}
        heads = rtx.selected(models, cfg, ['all'])
        self.assertEqual([d.name for d in heads], ['lidar_top','radar_front','radar_rear'])
        self.assertEqual(heads[0].path, '/World/laboratory_rover/base_link/lidar_top')
        self.assertEqual(heads[0].topic, '/lab/lidar')
        self.assertEqual(heads[1].kind, 'mmwave')
        # ±π 接缝附近的回波应保留，超出量程和俯仰范围的点应排除。
        xyz = [[-2,0,0],[-2,.001,0],[-2,-.001,0],[31,0,0],[1,0,2]]
        np.testing.assert_allclose(rtx.limit_points(heads[0], xyz), [xyz[:3]])
        with self.assertRaises(ValueError):
            list(sensing.devices(models, self.cfg))

    @skipIf(np is None,'需要 NumPy')
    def test_rover_custom_lidars_no_car_merge(self):
        cfg = configure.validate({'sensors':[
            dict(kind='lidar',name='lidar_front',xyz=[.2,0,.3],horizontal_fov_deg=200),
            dict(kind='lidar',name='lidar_rear',xyz=[-.2,0,.3],horizontal_fov_deg=200,rpy_deg=[0,0,180]),
        ]})
        received = self._pipeline({'qinglan_rover':configure.model(cfg)}, cfg)
        self.assertFalse(any(key.startswith('/car/') for key in received))
        tf = received['/tf_static'][0].transforms
        self.assertEqual({item.child_frame_id for item in tf}, {'lidar_front','lidar_rear'})
