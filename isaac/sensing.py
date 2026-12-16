"""青岚模拟载荷，Isaac Sim 5.1 / ROS 2 Jazzy / Python 3.11。

SimulationApp 创建后启用 ROS 2 Bridge 并加载可渲染的场景。启用 PhysX Scene
Query，保留 USD 刚体位姿写回。每次渲染后在同线程调用 tick(world.current_time)。
退出前 close() 释放渲染产品。ROS 上下文、/clock、底盘及飞控由调用者管理。

激光和毫米波输入取 PhysX 碰撞体的最近射线交点。忽略自身回波但保留自身遮挡。
不模拟反射率、雷达截面或真实多普勒。相机使用 Replicator RGB 和轴向深度。
图像时间戳是读取最近可用已渲染帧的仿真时刻，渲染管线可能有延迟。
机体 IMU 由连续三次物理位姿差分，时间戳位于中间采样点，延迟一帧。
采样率受渲染循环限制，默认每 20 ms 一帧，输出最高 50 Hz。
"""
from __future__ import annotations

from array import array
from collections import deque
from dataclasses import dataclass
from math import floor, isfinite, tan, pi
from zlib import crc32

from fleet import perception, radar, scan_merge
from fleet.profiles import NEW, load
from .driving import body_pose, feedback
from .vehicles import inverse, rotate


@dataclass(frozen=True)
class Device:
    model: str
    path: str
    name: str
    kind: str
    topic: str
    frame: str
    hz: float
    sdf: object
    spec: dict


def _ground_config(models, cfg):
    """从装配后的底盘确定车辆，差速车名称可由 TOML 自定义。"""
    rover = next((name for name, model in models.items()
                  if model.find("plugin[@name='gz::sim::systems::DiffDrive']") is not None), None)
    platform = next((k for k in ('car', *NEW) if 'ql_'+k in models), None)
    if rover is None and platform is None:
        return None, None, False
    if cfg is None:
        from fleet.assemble import ROOT
        if rover is not None:
            from qinglan_rover.configure import load_config
            cfg = load_config(ROOT/'config/rover.toml')
        elif platform in NEW:
            cfg = load(platform)
        else:
            from fleet.sensors import load_config
            cfg = load_config(ROOT/'config/car.toml')
    vehicle = rover or 'ql_'+platform
    expected = rover or (None if platform == 'car' else vehicle)
    if expected != cfg.get('vehicle', {}).get('name'):
        raise ValueError('车体与传感器配置不一致，请传入导出该模型所用的 TOML')
    return vehicle, cfg, rover is not None


def devices(models, car_cfg=None):
    """仅读取已经装配的 SDF，ROS 名称取自同一份车载配置。"""
    vehicle, car_cfg, _ = _ground_config(models, car_cfg)
    car = {s['name']: s for s in (car_cfg or {}).get('sensors', ())}
    for model_name, model in models.items():
        if model.get('name') != model_name:
            raise ValueError(f'模型名与 USD 挂载点不符 {model_name}')
        for link in model.findall('link'):
            for sensor in link.findall('sensor'):
                kind = sensor.get('type')
                name = sensor.get('name')
                imu = kind == 'imu' and name == 'body_imu' and model_name == vehicle
                if not imu and kind not in ('gpu_lidar', 'rgbd_camera', 'camera'):
                    continue
                path = f"/World/{model_name}/{link.get('name')}/{name}"
                if model_name == vehicle and not imu and name not in car:
                    raise ValueError(f'车载配置中缺少传感器 {name}')
                spec = car[name] if model_name == vehicle and not imu else {}
                topic = spec.get('topic', sensor.findtext('topic'))
                if kind == 'camera':
                    topic = topic.removesuffix('/image')
                yield Device(model_name, path, name, spec.get('kind', kind), topic,
                             sensor.findtext('gz_frame_id', name),
                             float(sensor.findtext('update_rate')), sensor, spec)


class Gate:
    """跳过错过的周期，不用同一帧伪造多次采样。仿真时钟回退时重置。"""
    def __init__(self, hz):
        if not isfinite(hz) or hz <= 0:
            raise ValueError('无效的传感器采样频率')
        self.hz = hz
        self.last = -1.
        self.slot = -1

    def due(self, t):
        if not isfinite(t) or t < 0:
            raise ValueError('仿真时钟无效')
        slot = floor(t * self.hz + 1e-8)
        fresh = t < self.last or slot != self.slot
        self.last, self.slot = t, slot
        return fresh


class Inertial:
    """按实际时间间隔作中心差分，输出机体系角速度和比力，四元数为 wxyz。"""
    def __init__(self):
        self.samples = deque(maxlen=3)

    def push(self, t, position, orientation):
        if self.samples:
            dt = t - self.samples[-1][0]
            if dt == 0:
                return None
            if dt < 0 or dt > .1:
                self.samples.clear()
        self.samples.append((t, position, orientation))
        if len(self.samples) < 3:
            return None
        first, middle, last = self.samples
        a, b = middle[0]-first[0], last[0]-middle[0]
        w0, w1 = feedback(first, middle)[1], feedback(middle, last)[1]
        gyro = tuple((b*x+a*y)/(a+b) for x, y in zip(w0, w1))
        accel = tuple(2*((z-y)/b-(y-x)/a)/(a+b) for x, y, z in zip(first[1], middle[1], last[1]))
        # 世界系重力沿 -Z。水平静止时机体测得 +g，自由落体时测得零。
        specific = rotate(inverse(middle[2]), (accel[0], accel[1], accel[2]+9.80665))
        return middle[0], middle[2], gyro, specific


def _imu(frame, data):
    from sensor_msgs.msg import Imu
    t, q, gyro, specific = data
    msg = Imu()
    msg.header.frame_id, msg.header.stamp = frame, _stamp(round(t*1e9))
    msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = map(float, q)
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, gyro)
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, specific)
    return msg


class Rays:
    def __init__(self, dev):
        import numpy as np
        lidar = dev.sdf.find('lidar')
        axes = []
        for axis in ('horizontal', 'vertical'):
            scan = lidar.find('scan/'+axis)
            start, stop = (float(scan.findtext(k)) for k in ('min_angle', 'max_angle'))
            axes.append(np.linspace(start, stop, int(scan.findtext('samples'))))
        self.width, self.height = map(len, axes)
        self.angles = axes[0]
        az, el = np.meshgrid(*axes)
        directions = np.stack([np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)], axis=-1)
        self.local = directions.reshape(-1, 3)
        self.lo, self.hi = (float(lidar.findtext('range/'+k)) for k in ('min', 'max'))
        self.noise = float(lidar.findtext('noise/stddev', '0'))
        self.rng = np.random.default_rng(crc32(dev.path.encode()))
        self.root = '/World/'+dev.model+'/'

    def sample(self, matrix, cast, vec):
        """USD 使用行向量，输出点坐标仍在每部雷达的 FLU 坐标系。"""
        import numpy as np
        directions = self.local @ matrix[:3,:3]
        directions /= np.linalg.norm(directions, axis=1, keepdims=True)
        origin = vec(*matrix[3,:3].tolist())
        ranges = np.full(len(self.local), np.inf)
        for i, ray in enumerate(directions.tolist()):
            # 从测量原点开始，近于最小量程的障碍物同样会遮挡远处。
            hit = cast(origin, vec(*ray), self.hi, True)
            if not hit.get('hit', False):
                continue
            if any(str(hit.get(k, '')).startswith(self.root) for k in ('collision', 'rigidBody')):
                continue
            distance = hit['distance']
            if self.lo <= distance <= self.hi:
                ranges[i] = distance
        valid = np.isfinite(ranges)
        if self.noise:
            ranges[valid] = np.clip(ranges[valid]+self.rng.normal(0., self.noise, valid.sum()), self.lo, self.hi)
        xyz = np.full(self.local.shape, np.nan, dtype='<f4')
        xyz[valid] = self.local[valid]*ranges[valid,None]
        return ranges, xyz.reshape(self.height, self.width, 3)


def intrinsics(cam):
    w, h = (int(cam.findtext('image/'+k)) for k in ('width', 'height'))
    focal = .5*w/tan(float(cam.findtext('horizontal_fov'))/2)
    return w, h, focal, (w-1)*.5, (h-1)*.5


def _buffer(annotator):
    import numpy as np
    data = annotator.get_data()
    if isinstance(data, dict):
        data = data.get('data')
    return np.asarray(data) if data is not None else np.empty(0)


class Video:
    """为已存在且安装方向正确的 USD Camera 建立渲染产品，不再旋转镜头。"""
    def __init__(self, dev):
        import omni.replicator.core as rep
        cam = dev.sdf.find('camera')
        self.w, self.h, self.f, self.cx, self.cy = intrinsics(cam)
        self.lo, self.hi = (float(cam.findtext('clip/'+k)) for k in ('near','far'))
        self.product = rep.create.render_product(dev.path, (self.w, self.h))
        self.rgb = rep.annotators.get('rgb')
        self.rgb.attach(self.product)
        self.depth = None
        if dev.kind == 'depth':
            self.depth = rep.annotators.get('distance_to_image_plane')
            self.depth.attach(self.product)
        self.misses = 0

    def read(self):
        import numpy as np
        image = _buffer(self.rgb)
        depth = _buffer(self.depth) if self.depth is not None else None
        if (image.shape not in ((self.h, self.w, 4), (self.h, self.w, 3))
                or (depth is not None and depth.shape not in ((self.h,self.w), (self.h,self.w,1)))):
            self.misses += 1
            return None
        self.misses = 0
        if depth is not None:
            depth = depth.reshape(self.h,self.w).astype('<f4', copy=True)
            depth[~np.isfinite(depth) | (depth < self.lo) | (depth > self.hi)] = np.nan
        return np.ascontiguousarray(image[:,:,:3], dtype=np.uint8), depth

    def close(self):
        for a in (self.rgb, self.depth):
            if a is not None:
                a.detach()
        self.product.destroy()


def _stamp(ns):
    from builtin_interfaces.msg import Time
    s, n = divmod(ns, 1_000_000_000)
    return Time(sec=s, nanosec=n)


def _cloud(xyz, frame, stamp):
    from sensor_msgs.msg import PointCloud2, PointField
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.height, msg.width = xyz.shape[:2]
    msg.is_bigendian = msg.is_dense = False
    msg.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i,k in enumerate('xyz')]
    msg.point_step, msg.row_step = 12, 12*msg.width
    msg.data = array('B', xyz.astype('<f4', copy=False).tobytes())
    return msg


def _scan(dev, beams, ranges, stamp):
    from sensor_msgs.msg import LaserScan
    scan = LaserScan()
    scan.header.frame_id, scan.header.stamp = dev.frame, stamp
    scan.angle_min, scan.angle_max = float(beams.angles[0]), float(beams.angles[-1])
    scan.angle_increment = float(beams.angles[1] - beams.angles[0])
    scan.scan_time = 1./dev.hz
    scan.range_min, scan.range_max = beams.lo, beams.hi
    scan.ranges = array('f', ranges.astype('float32').tobytes())
    return scan


def _image(pixels, frame, stamp, encoding):
    from sensor_msgs.msg import Image
    msg = Image()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.height, msg.width = pixels.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = msg.width*(3 if encoding == 'rgb8' else 4)
    msg.data = array('B', pixels.tobytes())
    return msg


def _info(cam, frame, stamp):
    from sensor_msgs.msg import CameraInfo
    msg = CameraInfo()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.width, msg.height = cam.w, cam.h
    msg.distortion_model = 'plumb_bob'
    msg.d = [0.]*5
    msg.k = [cam.f,0.,cam.cx,0.,cam.f,cam.cy,0.,0.,1.]
    msg.r = [1.,0.,0.,0.,1.,0.,0.,0.,1.]
    msg.p = [cam.f,0.,cam.cx,0.,0.,cam.f,cam.cy,0.,0.,0.,1.,0.]
    return msg


def _tf(parent, child, xyz, xyzw, stamp):
    from geometry_msgs.msg import TransformStamped
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, stamp
    tr = msg.transform
    tr.translation.x, tr.translation.y, tr.translation.z = map(float, xyz)
    tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w = map(float, xyzw)
    return msg


def _tf_matrix(parent, child, matrix, stamp):
    from pxr import Gf
    rot = Gf.Matrix4d(*matrix.reshape(-1).tolist()).ExtractRotationQuat().GetNormalized()
    return _tf(parent, child, matrix[3,:3], (*rot.GetImaginary(), rot.GetReal()), stamp)


class Sensors:
    """与 Gazebo 共用模型外参、话题和测量处理。请勿同时运行 fleet.perception。"""
    def __init__(self, node, stage, models, car_cfg=None):
        from omni.physx import get_physx_scene_query_interface
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan, PointCloud2, CameraInfo, Image
        from tf2_msgs.msg import TFMessage
        self.node, self.stage, self.models = node, stage, models
        self.query = get_physx_scene_query_interface()
        self.vehicle, self.car_cfg, rover = _ground_config(models, car_cfg)
        # 双轮车沿用 Gazebo 差速包的光学投影、静态外参及毫米波检测字段。
        self.perception, self.radar = perception, radar
        if rover:
            from qinglan_rover import node as rover_node, radar as rover_radar
            self.perception, self.radar = rover_node, rover_radar
        self.heads, self.videos, self.radars, self.pubs = [], {}, {}, {}
        self.tf_pub = node.create_publisher(TFMessage, '/tf', 10)
        self.tf_gate = Gate(30.)

        def pub(cls, topic):
            self.pubs[topic] = node.create_publisher(cls,topic,qos_profile_sensor_data)

        self.merge = not rover and self.vehicle == 'ql_car' and scan_merge.merge_enabled(self.car_cfg)
        if self.car_cfg is not None:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.static_pub = node.create_publisher(TFMessage, '/tf_static', qos)
            options = {} if rover else {'merge': self.merge}
            statics = [_tf(*tr, _stamp(0))
                       for tr in self.perception.static_transforms(self.car_cfg['sensors'], **options)]
            if statics:
                self.static_pub.publish(TFMessage(transforms=statics))
        if self.merge:
            pub(LaserScan, scan_merge.PREFIX+'/scan')
            pub(PointCloud2, scan_merge.PREFIX+'/points')
        for d in devices(models, self.car_cfg):
            prim = stage.GetPrimAtPath(d.path)
            if not prim.IsValid():
                raise ValueError('缺少传感器 USD 节点，请用当前配置重新导出 '+d.path)
            if d.kind == 'imu':
                from sensor_msgs.msg import Imu
                sensor = Inertial()
                pub(Imu, d.topic)
            elif d.kind in ('depth','camera'):
                if prim.GetTypeName() != 'Camera':
                    raise ValueError('需要 USD Camera '+d.path)
                self.videos[d.path] = Video(d)
                pub(Image,d.topic+'/image')
                pub(CameraInfo,d.topic+'/camera_info')
                if d.kind == 'depth':
                    pub(Image,d.topic+'/depth_image')
                    pub(PointCloud2,d.topic+'/points')
                sensor = self.videos[d.path]
            else:
                sensor = Rays(d)
                if d.kind == 'mmwave':
                    self.radars[d.path] = self.radar.RadarModel(d.spec)
                    pub(PointCloud2,d.topic+'/raw')
                    pub(PointCloud2,d.topic+'/detections')
                else:
                    if sensor.height == 1:
                        pub(LaserScan,d.topic+'/scan')
                    pub(PointCloud2,d.topic+'/points')
            self.heads.append((d, prim, sensor, Gate(d.hz)))

    def _frames(self, cache, stamp):
        import numpy as np
        from tf2_msgs.msg import TFMessage
        frames = []
        for name in self.models:
            if name == self.vehicle:
                continue
            root = self.stage.GetPrimAtPath('/World/'+name+'/base_link')
            base = np.array(cache.GetLocalToWorldTransform(root))
            parent = name+'/base_link'
            # world → 飞行器机体由 MapPublisher 统一发布，此处只维护机载传感器外参。
            inv = np.linalg.inv(base)
            for d,prim,_,_ in self.heads:
                if d.model != name:
                    continue
                relative = np.array(cache.GetLocalToWorldTransform(prim)) @ inv
                if d.kind == 'camera':
                    # USD 相机右、上、后，ROS 光学系右、下、前。
                    relative[1:3,:] *= -1
                frames.append(_tf_matrix(parent,d.frame,relative,stamp))
        if frames:
            self.tf_pub.publish(TFMessage(transforms=frames))

    def _video(self, d, cam, stamp):
        data = cam.read()
        if data is None:
            if cam.misses == 60:
                self.node.get_logger().warning('相机尚无有效帧，请检查渲染循环和 GPU '+d.path)
            return
        pixels, depth = data
        info = _info(cam, d.frame,stamp)
        self.pubs[d.topic+'/camera_info'].publish(info)
        self.pubs[d.topic+'/image'].publish(_image(pixels,d.frame,stamp,'rgb8'))
        if depth is not None:
            msg = _image(depth,d.frame,stamp,'32FC1')
            self.pubs[d.topic+'/depth_image'].publish(msg)
            cloud = self.pubs[d.topic+'/points']
            if cloud.get_subscription_count():
                cloud.publish(_cloud(self.perception.project(msg,info,cam.lo,cam.hi),d.frame,stamp))

    def _rays(self, d, beams, matrix, stamp, ns, scans):
        import carb
        import numpy as np
        from sensor_msgs.msg import PointCloud2, PointField
        mm = d.kind == 'mmwave'
        topic = d.topic+('/raw' if mm else '/points')
        if d.kind in ('gpu_lidar', 'lidar') and beams.height > 1 and not self.pubs[topic].get_subscription_count():
            return  # 多线雷达按订阅需求计算。
        ranges, points = beams.sample(matrix,self.query.raycast_closest,carb.Float3)
        self.pubs[topic].publish(_cloud(points,d.frame,stamp))
        if mm:
            good = points[np.isfinite(points[:,:,0])]
            rows = self.radars[d.path].process(good.tolist(),ns)
            self.pubs[d.topic+'/detections'].publish(self.radar._cloud(rows, stamp, d.frame, PointCloud2, PointField))
        elif beams.height == 1:
            scan = _scan(d,beams,ranges,stamp)
            self.pubs[d.topic+'/scan'].publish(scan)
            scans[d.name] = scan

    def reset_history(self):
        """位置跳变后重新采样，避免把复位位移当作 IMU 加速度或雷达相对速度。"""
        self.tf_gate = Gate(self.tf_gate.hz)
        for d, _, sensor, gate in self.heads:
            gate.last, gate.slot = -1., -1
            if d.kind == 'imu':
                sensor.samples.clear()
            elif d.kind == 'mmwave':
                self.radars[d.path] = self.radar.RadarModel(d.spec)

    def tick(self, sim_seconds):
        import numpy as np
        from pxr import UsdGeom
        ns = int(round(sim_seconds*1e9))
        stamp = _stamp(ns)
        cache = UsdGeom.XformCache()
        if self.tf_gate.due(sim_seconds):
            self._frames(cache,stamp)
        scans = {}
        for d,prim,sensor,gate in self.heads:
            if not gate.due(sim_seconds):
                continue
            if d.kind == 'imu':
                data = sensor.push(sim_seconds, *body_pose(cache, prim))
                if data is not None:
                    self.pubs[d.topic].publish(_imu(d.frame, data))
            elif d.path in self.videos:
                self._video(d,sensor,stamp)
            else:
                matrix = np.array(cache.GetLocalToWorldTransform(prim))
                self._rays(d,sensor,matrix,stamp,ns,scans)
        if self.merge and all(k in scans for k in scan_merge.SOURCES):
            # 一次 tick 内的两帧具有相同仿真时间。后处理与 Gazebo 共享投影算法。
            pair = [scans[k] for k in scan_merge.SOURCES]
            values, xyz, limit = scan_merge.project(self.car_cfg,pair)
            from sensor_msgs.msg import LaserScan
            msg = LaserScan()
            msg.header.frame_id, msg.header.stamp = scan_merge.FRAME, stamp
            msg.angle_min, msg.angle_max, msg.angle_increment = -pi, pi-scan_merge.STEP, scan_merge.STEP
            msg.scan_time, msg.range_max, msg.ranges = pair[0].scan_time, limit, array('f',values)
            self.pubs[scan_merge.PREFIX+'/scan'].publish(msg)
            self.pubs[scan_merge.PREFIX+'/points'].publish(
                _cloud(np.asarray(xyz,dtype='<f4').reshape(1,-1,3),scan_merge.FRAME,stamp))

    def close(self):
        for video in self.videos.values():
            video.close()
        self.videos.clear()
