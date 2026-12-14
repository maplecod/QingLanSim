"""Isaac Sim 5.1 原生 RTX 比较通道。保持原始感知接口不变，单独发布 XYZ 点云。"""
import math
from .sensing import devices,_cloud,_stamp


def selected(models,cfg,wanted):
    heads=[h for h in devices(models,cfg) if h.kind in ('lidar','gpu_lidar','mmwave')]
    names={h.name for h in heads}
    bad=set(wanted)-names-{'all'}
    if bad:raise ValueError('当前模型可用的 RTX 安装点 '+', '.join(sorted(names)))
    return [h for h in heads if 'all' in wanted or h.name in wanted]


def limit_points(dev,raw):
    """按共同配置裁掉视场外回波，保持原生 RTX 采样密度，不插补。"""
    import numpy as np
    points=np.asarray(raw,dtype=np.float32)
    if not points.size:return points.reshape(1,0,3)
    points=points.reshape(-1,3)
    rays=dev.sdf.find('lidar')
    az,el=(rays.find('scan/'+ax) for ax in ('horizontal','vertical'))
    x,y,z=points.T
    r=np.linalg.norm(points,axis=1)
    yaw=np.arctan2(y,x)
    pitch=np.arctan2(z,np.hypot(x,y))
    valid=(r>=float(rays.findtext('range/min')))&(r<=float(rays.findtext('range/max')))
    for axis,values in ((az,yaw),(el,pitch)):
        # 360° 雷达在 SDF 中只采一次 ±π。RTX 点是连续方位，保留跨接缝的完整视场。
        if axis is az and dev.spec.get('horizontal_fov_deg') == 360:
            continue
        low,high=float(axis.findtext('min_angle')),float(axis.findtext('max_angle'))
        # 单线激光的对照通道仅取水平附近的回波。主通道束数由 TOML 定义。
        if axis is el and int(axis.findtext('samples'))==1:
            low,high=-math.radians(1.5),math.radians(1.5)
        valid &= (values>=low)&(values<=high)
    return points[valid].reshape(1,-1,3)


class Comparison:
    def __init__(self,node,models,cfg,wanted,profile):
        import omni.kit.commands
        import omni.replicator.core as rep
        from pxr import Gf
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import qos_profile_sensor_data
        self.active=[]
        self.frames=0
        self.node=node
        for dev in selected(models,cfg,wanted):
            radar=dev.kind=='mmwave'
            args={'omni:sensor:tickRate':int(round(dev.hz))} if radar else {'config':profile}
            cmd='IsaacSensorCreateRtxRadar' if radar else 'IsaacSensorCreateRtxLidar'
            ok,prim=omni.kit.commands.execute(cmd,path='/RTX',parent=dev.path,
                        translation=Gf.Vec3d(0,0,0),orientation=Gf.Quatd(1,0,0,0),
                        visibility=False,force_camera_prim=False,**args)
            if not ok or not prim or not str(prim.GetPath()).startswith(dev.path+'/'):
                raise RuntimeError('RTX 未能挂到 '+dev.path+'，请检查配置与传感器扩展')
            product=rep.create.render_product(str(prim.GetPath()),[1,1])
            ann=rep.AnnotatorRegistry.get_annotator('IsaacExtractRTXSensorPointCloudNoAccumulator')
            ann.attach([product])
            topic=dev.topic+'/rtx_points'
            pub=node.create_publisher(PointCloud2,topic,qos_profile_sensor_data)
            self.active.append([dev,product,ann,pub,False])
            node.get_logger().info(f'RTX 比较通道 {prim.GetPath()} → {topic}')

    def tick(self,sim):
        self.frames+=1
        for row in self.active:
            dev,_,ann,pub,_=row
            data=ann.get_data()
            if isinstance(data,dict):data=data.get('data')
            if data is not None:
                if hasattr(data,'numpy'):data=data.numpy()
                p=limit_points(dev,data)
                if p.size:
                    pub.publish(_cloud(p,dev.frame,_stamp(round(sim*1e9))))
                    row[4]=True
            if self.frames==180 and not row[4]:
                self.node.get_logger().warning(f'{dev.name} 暂无有效 RTX 点。检查渲染器、射线配置、可见物体和 GPU 内存。')

    def close(self):
        for dev,product,ann,pub,_ in self.active:
            ann.detach()
            product.destroy()
        self.active.clear()
