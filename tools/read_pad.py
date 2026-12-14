#!/usr/bin/env python3
"""青岚车顶双尺度 ArUco 识别与米制位姿。只发布观测，不直接下发飞行命令。"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import copy
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0,str(ROOT))
from fleet import pad

PREFIX = '/quad/landing'
PAD_ID = pad.PAYLOAD


def gray_image(msg, cv2):
    """解读带行填充的 8 位图像，不依赖 cv_bridge。"""
    import numpy as np

    enc = msg.encoding.lower()
    channels = {'mono8': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(enc)
    if channels is None:
        raise ValueError(f'无法识别图像编码 {enc}')
    h, w, step = msg.height, msg.width, msg.step
    if h <= 0 or w <= 0 or step < w * channels or len(msg.data) < h * step:
        raise ValueError('图像尺寸、行步长或数据长度无效')
    rows = np.frombuffer(msg.data, dtype=np.uint8, count=h * step).reshape(h, step)
    pixels = rows[:, :w * channels]
    if channels == 1:
        return np.ascontiguousarray(pixels)
    code = getattr(cv2, 'COLOR_' + enc[:-1].upper() + '2GRAY')
    return cv2.cvtColor(pixels.reshape(h, w, channels), code)


def make_detector(cv2):
    """OpenCV 4.5/4.6 及新版 ArucoDetector 使用同一字典和检测参数。"""
    if not hasattr(cv2, 'aruco'):
        raise ValueError('需要包含 cv2.aruco 的 OpenCV，请检查当前 Python 环境')
    ar = cv2.aruco
    code = ar.getPredefinedDictionary(getattr(ar, pad.DICTIONARY))
    params = ar.DetectorParameters() if hasattr(ar,'DetectorParameters') else ar.DetectorParameters_create()
    params.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 3
    # 默认合并阈值可能吞掉黑边与白底的相邻四边形，尤其是中远距离正视。
    params.minMarkerDistanceRate = .02
    params.minMarkerPerimeterRate = .03
    params.adaptiveThreshWinSizeMax = 23
    params.errorCorrectionRate = .6
    if hasattr(ar,'ArucoDetector'):
        return ar.ArucoDetector(code,params).detectMarkers
    return lambda gray: ar.detectMarkers(gray,code,parameters=params)


def select_marker(corners, ids, width, height):
    """仅选登记的两个 ID。优先完整且像素较大的码，遇到重复或矛盾的候选时拒绝。"""
    import numpy as np
    if ids is None:
        return None
    candidates = {}
    for raw, marker in zip(corners, np.asarray(ids).ravel()):
        marker = int(marker)
        if marker not in pad.SIZES:
            continue
        p = np.asarray(raw,dtype=float)
        if p.size != 8 or not np.isfinite(p).all():
            continue
        p = p.reshape(4,2)
        if np.any(p < 3) or np.any(p > (width-4,height-4)):
            continue
        e = np.roll(p,-1,axis=0)-p
        n = np.roll(e,-1,axis=0)
        length = np.linalg.norm(e,axis=1)
        if min(length) < 20 or np.any(e[:,0]*n[:,1]-e[:,1]*n[:,0] <= 0):
            continue
        # 对角线交点在透视投影下仍是板中心。角点均值只在仿射投影时成立。
        h = np.c_[p,np.ones(4)]
        center = np.cross(np.cross(h[0],h[2]),np.cross(h[1],h[3]))
        if abs(center[2]) < 1.e-8:
            continue
        if marker in candidates:
            return None
        candidates[marker] = dict(marker_id=marker, side_m=pad.SIZES[marker],
                                  center_px=(center[:2]/center[2]).tolist(),
                                  corners_px=p.tolist(), edge_px=float(np.mean(length)))
    if not candidates:
        return None
    if len(candidates)==2:
        outer,inner = candidates[pad.OUTER],candidates[pad.INNER]
        delta = np.linalg.norm(np.subtract(outer['center_px'],inner['center_px']))
        ratio = inner['edge_px']/outer['edge_px'] * outer['side_m']/inner['side_m']
        if delta > max(4.,.025*outer['edge_px']) or not .65 < ratio < 1.35:
            return None
    result = max(candidates.values(), key=lambda item:item['edge_px'])
    result['ids'] = sorted(candidates)
    return result


def calibration(info, image):
    """只有标定参数与当前帧匹配时才计算米制位姿。支持无畸变与常用针孔模型。"""
    import numpy as np
    if info is None or (info.width,info.height)!=(image.width,image.height):
        return None
    if (not image.header.frame_id or
            (info.header.frame_id and info.header.frame_id!=image.header.frame_id)):
        return None
    k = np.asarray(info.k,dtype=float)
    d = np.asarray(info.d,dtype=float)
    if (k.size!=9 or not np.isfinite(k).all() or k[0]<=0 or k[4]<=0 or k[8]!=1
            or not np.isfinite(d).all() or d.size not in (0,4,5,8,12,14)
            or (np.any(d) and info.distortion_model not in ('plumb_bob','rational_polynomial'))):
        return None
    return k.reshape(3,3), d if d.size else None


def quaternion(matrix):
    """旋转矩阵转 ROS 四元数 xyzw，正下视时旋转角接近 π。"""
    import numpy as np
    r = matrix
    a = np.array([
        [r[0,0]-r[1,1]-r[2,2], r[0,1]+r[1,0], r[0,2]+r[2,0], r[2,1]-r[1,2]],
        [r[1,0]+r[0,1], r[1,1]-r[0,0]-r[2,2], r[1,2]+r[2,1], r[0,2]-r[2,0]],
        [r[2,0]+r[0,2], r[2,1]+r[1,2], r[2,2]-r[0,0]-r[1,1], r[1,0]-r[0,1]],
        [r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], np.trace(r)]])
    q = np.linalg.eigh(a)[1][:,-1]
    return (q if q[3]>=0 else -q).tolist()


def estimate(cv2, match, intrinsics):
    """标记上边朝向车头。板坐标为前左上，结果表示板在相机光学系中的位姿。"""
    import numpy as np
    if not match or intrinsics is None:
        return None
    h = .5*match['side_m']
    points = np.array([[h,h,0.],[h,-h,0.],[-h,-h,0.],[-h,h,0.]],dtype=float)
    pixels = np.asarray(match['corners_px'],dtype=float)
    K,D = intrinsics
    ok,r,t = cv2.solvePnP(points,pixels,K,D,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(r).all() or not np.isfinite(t).all():
        return None
    rot = cv2.Rodrigues(r)[0]
    xyz = t.reshape(3)
    if np.dot(rot[:,2],xyz)>=0 or np.min((points@rot.T+xyz)[:,2])<=0:
        return None
    fitted = cv2.projectPoints(points,r,t,K,D)[0].reshape(4,2)
    error = float(np.sqrt(np.mean(np.sum((pixels-fitted)**2,axis=1))))
    if not math.isfinite(error) or error>2.:
        return None
    return dict(position_m=xyz.tolist(),orientation_xyzw=quaternion(rot),reprojection_px=error)


def analyze(cv2, detector, gray, intrinsics=None):
    corners, ids, _ = detector(gray)
    match = select_marker(corners,ids,gray.shape[1],gray.shape[0])
    if match:
        match['pose'] = estimate(cv2, match, intrinsics)
    return match


def offline(path, cv2, detector, hfov=None):
    import numpy as np
    raw=np.frombuffer(path.read_bytes(),dtype=np.uint8)
    gray=cv2.imdecode(raw,cv2.IMREAD_GRAYSCALE) if raw.size else None
    if gray is None:
        raise ValueError(f'无法解码图像 {path}')
    cam=None
    if hfov is not None:
        if not 0<hfov<180:
            raise ValueError('水平视场角应在 0 到 180 度之间')
        height,width=gray.shape
        focal=width/(2*math.tan(math.radians(hfov)/2))
        cam=(np.array([[focal,0.,(width-1)/2],[0.,focal,(height-1)/2],[0.,0.,1.]]),None)
    data=analyze(cv2,detector,gray,cam)
    print(json.dumps(dict(visible=bool(data),qr=PAD_ID if data else '',**(data or {})),
                     ensure_ascii=False, allow_nan=False))
    return 0 if data else 1


class PadReader:
    def __init__(self,node,worker,cv2,detector,topic,info_topic,timeout):
        from geometry_msgs.msg import PolygonStamped, Point32, PointStamped, PoseStamped
        from rclpy.clock import Clock,ClockType
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image,CameraInfo
        from std_msgs.msg import Bool,String,Int32

        self.node, self.worker = node,worker
        self.cv2,self.detector = cv2,detector
        self.types=(Bool,String,Int32,PolygonStamped,Point32,PointStamped,PoseStamped)
        self.timeout=timeout
        self.pending=self.last_frame=self.last_blank=self.info=None
        self.last_id=None
        from qinglan_io.channels import pad_results
        msg_types = {t.__name__: t for t in self.types}
        self.pubs = {p.topic.rsplit('/',1)[1]: node.create_publisher(
            msg_types[p.message.split('/')[1]], p.topic, 1) for p in pad_results()}
        qos=copy(qos_profile_sensor_data)
        qos.depth=1
        self.cam=node.create_subscription(CameraInfo,info_topic,self.camera,qos)
        self.sub=node.create_subscription(Image,topic,self.receive,qos)
        clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.timer=node.create_timer(min(.02,timeout/2),self.poll,clock=clock)
        node.get_logger().info(f'读取 {topic} 与 {info_topic}，识别 {pad.DICTIONARY} 的 {list(pad.SIZES)}')

    def camera(self,info):
        self.info=info

    def process(self,msg,info):
        return analyze(self.cv2,self.detector,gray_image(msg,self.cv2),calibration(info,msg))

    def receive(self,msg):
        self.poll()
        if self.pending is None:
            self.pending=(time.monotonic(),msg.header,self.worker.submit(self.process,msg,self.info))

    def poll(self):
        now=time.monotonic()
        if self.pending is not None and self.pending[2].done():
            started,header,job=self.pending
            self.pending=None
            try:
                result=job.result()
            except (self.cv2.error,ValueError,TypeError,BufferError,ArithmeticError) as exc:
                self.node.get_logger().warning(f'标记识别失败，{exc}',throttle_duration_sec=5.)
                result=None
            if now-started<self.timeout:
                self.last_frame=started
                self.last_blank=None
                self.publish(header,result)
        if self.last_frame is not None and now-self.last_frame<self.timeout:
            return
        if self.last_blank is None or now-self.last_blank>=self.timeout:
            self.last_blank=now
            self.publish(None,None)

    def publish(self,header,data):
        Bool,String,Int32,PolygonStamped,Point32,PointStamped,PoseStamped=self.types
        marker=data['marker_id'] if data else -1
        pose=data.get('pose') if data else None
        poly=PolygonStamped()
        if header is not None:
            poly.header=header
        if data:
            poly.polygon.points=[Point32(x=x,y=y,z=0.) for x,y in data['corners_px']]
            center=PointStamped()
            center.header=header
            center.point.x,center.point.y=data['center_px']
            self.pubs['center_px'].publish(center)
        if pose:
            msg=PoseStamped()
            msg.header=header
            p,q=msg.pose.position,msg.pose.orientation
            p.x,p.y,p.z=pose['position_m']
            q.x,q.y,q.z,q.w=pose['orientation_xyzw']
            self.pubs['pose'].publish(msg)
        self.pubs['pose_valid'].publish(Bool(data=pose is not None))
        self.pubs['corners'].publish(poly)
        self.pubs['marker_id'].publish(Int32(data=marker))
        self.pubs['qr'].publish(String(data=PAD_ID if data else ''))
        self.pubs['visible'].publish(Bool(data=bool(data)))
        if self.last_id!=marker:
            self.last_id=marker
            self.node.get_logger().info(f'当前板面标记 {marker}，-1 表示不可见',throttle_duration_sec=1.)


def live(opts, cv2, detector, ros_args):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=ros_args)
    node = rclpy.create_node('ql_pad_reader')
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            reader = PadReader(node, worker, cv2, detector, opts.topic, opts.camera_info, opts.timeout)
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--image', type=Path, help='独立检查本地双尺度标记图，输出 JSON')
    parser.add_argument('--camera-info',default=PREFIX+'/camera_info',help='下视相机 CameraInfo 话题')
    parser.add_argument('--hfov-deg',type=float,help='仅离线照片，水平视场角，假定主点居中且无畸变')
    parser.add_argument('--topic', default=PREFIX + '/image', help='ROS 2 原始图像话题')
    parser.add_argument('--timeout', type=float, default=.5, help='检测结果过期秒数，默认 0.5')
    args = sys.argv[1:]
    cut = args.index('--ros-args') if '--ros-args' in args else len(args)
    opts = parser.parse_args(args[:cut])
    if not math.isfinite(opts.timeout) or opts.timeout < .05:
        parser.error('--timeout 必须为至少 0.05 秒的有限数值')
    try:
        import cv2
        import numpy
    except ImportError as exc:
        parser.error(f'需要支持 ArUco 的 OpenCV 和 NumPy。{exc}')
    try:
        detector = make_detector(cv2)
        if opts.image is not None:
            return offline(opts.image, cv2, detector, opts.hfov_deg)
        return live(opts, cv2, detector, args[cut:])
    except ImportError as exc:
        parser.error(f'实时模式请先加载 ROS 2 环境。{exc}')
    except (AttributeError, OSError, ValueError, cv2.error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    sys.exit(main())
