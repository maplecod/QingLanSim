"""直接使用已交付的模型核查水平扫线、相机前视和物理间隙。单位为米。"""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from fleet.assemble import ROOT
from fleet.bridge import interfaces
from fleet.perception import static_transforms
from fleet.sensors import load_config
from tools.preview import bounds, geometry, matrix, pose


def model(kind):
    return ET.parse(ROOT / 'models' / ('ql_'+kind) / 'model.sdf').find('model')


def solids(m):
    for link in m.findall('link'):
        parent=matrix(pose(link))
        for part in link:
            if part.tag in ('visual','collision'):
                geom=geometry(link.get('name'),0,parent,part)
                yield link.get('name'),part,tuple(bounds(geom))


def hit(origin, angle, rect, maximum):
    """正向射线与保守平面包围盒的交集，从距离零起算，不用最小量程隐藏自遮挡。"""
    near,far=0.,maximum
    for start,step,(lo,hi) in zip(origin,(math.cos(angle),math.sin(angle)),rect):
        if abs(step)<1e-10:
            if not lo<=start<=hi:return False
        else:
            a,b=(lo-start)/step,(hi-start)/step
            near,far=max(near,min(a,b)),min(far,max(a,b))
            if near>far:return False
    return True


class Visibility(unittest.TestCase):
    def test_two_scanners_and_clearance(self):
        car=model('car')
        heads=car.findall("link/sensor[@type='gpu_lidar']")
        heads=[s for s in heads if s.findtext('topic').startswith('/ql_gz/lidar/')]
        self.assertEqual({s.get('name') for s in heads},{'lidar_front','lidar_rear'})
        # 默认姿态下对整车所有可见几何和碰撞几何做保守检查。
        parts=list(solids(car))
        bearings=set()
        for head in heads:
            x,y,z,r,p,yaw=pose(head)
            self.assertEqual((z,r,p),(.510,0,0))
            self.assertLess(max(h[2][1] for _,item,h in parts if 'tread' in item.get('name')),z)
            section=[(part.get('name'),box[:2]) for _,part,box in parts if box[2][0]<=z<=box[2][1]]
            self.assertTrue(section)  # 车舱处于同一水平面，不能跳过。
            pad=[box for _,part,box in parts if 'pad_' in part.get('name')]
            self.assertGreaterEqual(min(b[2][0] for b in pad)-z,.0999)
            scan=head.find('lidar/scan/horizontal')
            lo,hi,n=(float(scan.findtext(k)) for k in ('min_angle','max_angle','samples'))
            self.assertEqual(n,541)
            self.assertAlmostEqual(math.degrees(hi-lo),270.)
            for i in range(int(n)):
                a=yaw+lo+i*(hi-lo)/(n-1)
                bearings.add(round(math.degrees(a)*2)%720)
                for name,rect in section:
                    self.assertFalse(hit((x,y),a,rect,30.), (head.get('name'),i,name))
        self.assertEqual(bearings,set(range(720)))

    def test_docked_quad_above_both_lidars(self):
        world=ET.parse(ROOT/'worlds/demo_dock.sdf').find('world')
        q=world.find("model[@name='ql_quad']")
        c=world.find("model[@name='ql_car']")
        ground=min(h[2][0] for _,_,h in solids(q))
        scan=max(pose(c.find("link/sensor[@name='lidar_"+d+"']"))[2] for d in ('front','rear'))
        # 允许滑橇把初始 6 mm 放置间隙完全压掉。
        self.assertGreater(pose(q)[2]+ground-.006-(pose(c)[2]+scan),.289)

    def test_virtual_frame_and_channels(self):
        cfg=load_config(ROOT/'config/car.toml')
        transforms={child:(pos,rot) for _,child,pos,rot in static_transforms(cfg['sensors'])}
        self.assertEqual(transforms['lidar_top'],((.36,0.,.51),(0.,0.,0.,1.)))
        rows,outputs=interfaces(cfg)
        direct={s['ros_topic_name'] for s in rows}
        all_topics={s['topic'] for s in outputs}
        for data in ('scan','points'):
            for name in ('front','rear'):
                self.assertIn(f'/car/lidar/{name}/{data}',direct)
            self.assertNotIn('/car/lidar/top/'+data,direct)
            self.assertIn('/car/lidar/top/'+data,all_topics)
        cfg['sensors']=[s for s in cfg['sensors'] if s['name']!='lidar_front']
        self.assertFalse(any(t[1]=='lidar_top' for t in static_transforms(cfg['sensors'])))

    def test_level_camera_and_swept_prop(self):
        plane=model('plane')
        parts=list(solids(plane))
        hub=pose(plane.find("link[@name='rotor_puller']"))
        self.assertAlmostEqual(hub[4],math.pi/2)
        front=max(box[0][1] for name,part,box in parts if name=='CenterWheel')
        link=plane.find("link[@name='gimbal_pitch_link']")
        cam=link.find("sensor[@name='gimbal_camera']")
        pivot=pose(link)
        self.assertEqual(pivot[3:],[0.,0.,0.])
        self.assertEqual(pose(cam)[3:],[0.,0.,0.])
        x,y,z=(a+b for a,b in zip(pivot[:3],pose(cam)[:3]))
        self.assertAlmostEqual(x-front,.046)
        self.assertAlmostEqual(y,0.)
        spec=cam.find('camera')
        slope=math.tan(float(spec.findtext('horizontal_fov'))/2)
        slope*=float(spec.findtext('image/height'))/float(spec.findtext('image/width'))
        gaps=[]
        for name,part,box in parts:
            (a,b),(c,d),(e,f)=box
            if b<=x:continue
            # 桨叶绕 +X 转动，YZ 包围盒最远角点扫过的圆盘包含所有相位。
            if name=='rotor_puller':
                radius=math.hypot(max(abs(c-hub[1]),abs(d-hub[1])),max(abs(e-hub[2]),abs(f-hub[2])))
                e=hub[2]-radius
            gap=e-(z+(b-x)*slope)
            self.assertGreater(gap,0.,part.get('name'))
            gaps.append(gap)
        self.assertGreater(min(gaps),.002)

    def test_ground_and_gear_gap(self):
        p=model('plane')
        pivot=pose(p.find("link[@name='gimbal_pitch_link']"))
        wheel=[b for k,_,b in solids(p) if k=='CenterWheel']
        ground=min(b[2][0] for b in wheel)
        front=max(b[0][1] for b in wheel)
        # 相机球体与镜筒由以俯仰轴为心的球包住，对全部偏航和俯仰角成立。
        pitch=p.find("link[@name='gimbal_pitch_link']")
        for tag in ('collision','visual'):
            for obj in pitch.findall(tag):
                g=obj.find('geometry')[0]
                r=float(g.findtext('radius'))
                if g.tag=='cylinder':
                    self.assertAlmostEqual(pose(obj)[4],math.pi/2)
                    r=math.hypot(r,pose(obj)[0]+float(g.findtext('length'))/2)
                else:
                    self.assertEqual(g.tag,'sphere')
                    self.assertEqual(pose(obj)[:3],[0.,0.,0.])
                self.assertGreater(pivot[2]-r-ground,.010)
                self.assertGreater(pivot[0]-r-front,.004)
