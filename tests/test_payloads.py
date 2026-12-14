"""从实际导出的 SDF、PNG 和话题配置反查新载荷，离线使用标准库。"""
import math
from pathlib import Path
from struct import unpack
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zlib

from fleet import pad, bridge
from fleet.assemble import ROOT, build_world, quad_pose_on_car
from tools.gimbal import commands
from tools.preview import matrix, pose, parse, bounds
from tools.read_pad import PAD_ID


def model(k):
    return ET.parse(ROOT/'models'/('ql_'+k)/'model.sdf').find('model')


class Deck(unittest.TestCase):
    def test_marker_geometry(self):
        # 常量由 OpenCV 的 drawMarker 独立生成，1 白、0 黑。
        expected={31:('00000000','00000010','01001010','01011110','01111110','00111100','01111010','00000000'),
                   0:('00000000','00001110','01000110','01101110','00110000','00010100','01001100','00000000')}
        p=model('car')
        self.assertEqual(PAD_ID, pad.PAYLOAD)
        self.assertEqual(pad.SIZES, {31:.560,0:.064})
        self.assertEqual(pad.DICTIONARY,'DICT_6X6_50')
        self.assertFalse(p.findall(".//collision[@name='c_pad_aruco']"))
        self.assertTrue(all('aruco' not in c.get('name') for c in p.iter('collision')))
        for marker,side in pad.SIZES.items():
            pitch=side/8
            grid=[['1']*8 for _ in range(8)]
            for part in p.findall('link/visual'):
                if not part.get('name').startswith(f'v_pad_aruco_{marker}_'):continue
                x,y,z=pose(part)[:3]
                a,b,c=map(float,part.findtext('geometry/box/size').split())
                self.assertAlmostEqual(a,pitch)
                self.assertAlmostEqual(z+c/2,.8)
                self.assertLess(max(map(float,part.findtext('material/diffuse').split()[:3])),.05)
                for i in range(8):
                    for j in range(8):
                        if abs(.36+(3.5-i)*pitch-x)<a/2 and abs((3.5-j)*pitch-y)<b/2:
                            grid[i][j]='0'
            self.assertEqual(tuple(map(''.join,grid)),expected[marker])
        # 未侵入外码各格中心，光学中心在近地时仍与平台中心重合。
        self.assertLess(pad.SIZES[0],pad.SIZES[31]/8)
        self.assertGreaterEqual((pad.WHITE_SIZE-pad.SIZES[31])/2+.00001,pad.SIZES[31]/8)

    def test_reference(self):
        png=(ROOT/'docs/images/QL-PAD-01.png').read_bytes()
        width,height=unpack('>II',png[16:24])
        self.assertEqual((width,height),(1400,1400))
        n=png.index(b'IDAT')
        pixels=zlib.decompress(png[n+4:n+4+int.from_bytes(png[n-4:n],'big')])
        for marker,side in pad.SIZES.items():
            step=round(side*2000/8)
            def read(i,j):
                row=700+int((i-3.5)*step)
                col=700+int((j-3.5)*step)
                return '1' if pixels[row*(1+width)+1+col] else '0'
            self.assertEqual(tuple(''.join(read(i,j) for j in range(8)) for i in range(8)),pad.grid(marker))

    def test_plate_and_skids(self):
        plate=model('car').find("link/collision[@name='c_pad_plate']")
        x,y,z=pose(plate)[:3]
        a,b,c=map(float,plate.findtext('geometry/box/size').split())
        self.assertEqual((x,y,a,b),(.36,0.,.80,.80))
        self.assertAlmostEqual(z+c/2,.8)
        quad=parse(ROOT/'models/ql_quad/model.sdf')
        for geom in quad['hulls']:
            (x0,x1),(y0,y1),(z0,z1)=bounds(geom)
            self.assertLess(max(-x0,x1,-y0,y1),.4)
            self.assertGreaterEqual(z0,-.230001)
        self.assertGreater(.4-(.174+.13962),.08)
        for name in ('lidar_front', 'lidar_rear'):
            scan=pose(model('car').find(f"link/sensor[@name='{name}']"))[2]
            self.assertGreater(z-c/2-scan,.25)

    def test_dock(self):
        w=ET.parse(ROOT/'worlds/demo_dock.sdf')
        car=w.find("world/model[@name='ql_car']")
        quad=w.find("world/model[@name='ql_quad']")
        self.assertEqual(car.findtext('static'),'false')
        self.assertEqual(quad.findtext('static'),'false')
        self.assertAlmostEqual(pose(quad)[0]-pose(car)[0],.36)
        self.assertAlmostEqual(pose(quad)[2]-pose(car)[2]-.8-.23,.006)
        self.assertEqual(pose(quad)[1],pose(car)[1])
        x,y,z,a=quad_pose_on_car((1,2,.015,90),'beside')
        self.assertAlmostEqual(x,-1)
        self.assertAlmostEqual(y,2.36)
        self.assertAlmostEqual(z,.255)
        self.assertEqual(a,90)

    def test_optical_check(self):
        w=ET.parse(ROOT/'worlds/demo_pad_check.sdf')
        q=w.find("world/model[@name='ql_quad']")
        car=w.find("world/model[@name='ql_car']")
        for obj in (q,car):
            self.assertEqual(obj.findtext('static'),'true')
            self.assertFalse(obj.findall('plugin'))
        camera=q.find("link/sensor[@name='landing_camera']")
        h=pose(q)[2]+pose(camera)[2]-pose(car)[2]-.8
        self.assertAlmostEqual(h,1.)
        hfov=float(camera.findtext('camera/horizontal_fov'))
        v=2*h*math.tan(hfov/2)*720/960
        self.assertGreater(v,.8)
        self.assertGreater(pad.SIZES[pad.INNER]/8/v*720,3.)


class Sensors(unittest.TestCase):
    def test_quad(self):
        quad=model('quad')
        self.assertEqual(len(quad.findall(".//sensor[@type='gpu_lidar']")),2)
        for tag,direction in (('up',1),('down',-1)):
            s=quad.find(f"link/sensor[@name='lidar_{tag}']")
            self.assertAlmostEqual(matrix(pose(s))[2][0],direction)
            self.assertEqual(s.findtext('topic'),'/quad/lidar/'+tag)
            for key,expected in (('horizontal',145),('vertical',25)):
                st=s.find('lidar/scan/'+key)
                self.assertEqual(int(st.findtext('samples')),expected)
                self.assertAlmostEqual(float(st.findtext('min_angle')),-float(st.findtext('max_angle')))
            if direction<0:self.assertLess(float(s.findtext('lidar/range/min')),.23+pose(s)[2])
        cam=quad.find("link/sensor[@name='landing_camera']")
        self.assertAlmostEqual(matrix(pose(cam))[2][0],-1.)

    def test_gimbal(self):
        p=model('plane')
        for name,parent,axis,lo,hi in (('yaw','base_link','0 0 1',-120,120),
                                      ('pitch','gimbal_yaw_link','0 1 0',0,90)):
            joint=p.find(f"joint[@name='gimbal_{name}']")
            self.assertEqual(joint.findtext('parent'),parent)
            self.assertEqual(joint.findtext('child'),f'gimbal_{name}_link')
            self.assertEqual(joint.findtext('axis/xyz'),axis)
            for tag,value in (('lower',lo),('upper',hi)):
                self.assertAlmostEqual(math.degrees(float(joint.findtext('axis/limit/'+tag))),value)
            plugin=next(k for k in p.findall('plugin') if k.findtext('topic')==f'/plane/gimbal/{name}_cmd')
            self.assertEqual(plugin.findtext('joint_name'),joint.get('name'))
            self.assertEqual(plugin.findtext('use_velocity_commands'),'true')
        cam=p.find("link[@name='gimbal_pitch_link']/sensor[@name='gimbal_camera']")
        self.assertEqual(cam.findtext('topic'),'/plane/gimbal/image')
        self.assertEqual(cam.findtext('camera/image/width'),'1280')
        self.assertEqual(cam.findtext('camera/image/height'),'720')
        self.assertEqual(cam.findtext('gz_frame_id'),'plane_gimbal_optical')
        self.assertAlmostEqual(pose(cam)[0],.02)

    def test_command_limits(self):
        lines=commands(-120,90)
        self.assertAlmostEqual(float(lines[0][-1].split()[-1]),-2*math.pi/3)
        self.assertAlmostEqual(float(lines[1][-1].split()[-1]),math.pi/2)
        self.assertEqual(len(commands(0)),1)
        for pair in ((121,0),(0,91),(0,-1),(float('nan'),0),(None,None)):
            with self.assertRaises(ValueError):commands(*pair)

    def test_aircraft_bridge(self):
        for name in ('plane','quad'):
            table=bridge.aircraft(name)
            self.assertEqual((ROOT/'config'/f'{name}_bridge.yaml').read_text('utf8'),bridge.bridge_yaml(table))
            s=model(name)
            for entry in table:
                topic=entry['gz_topic_name']
                if topic=='/clock':continue
                if entry['direction']=='ROS_TO_GZ':
                    self.assertTrue(topic.endswith('_cmd'))
                registered={e.text for e in s.iter('topic')} | {e.text for e in s.iter('camera_info_topic')}
                self.assertIn(topic.removesuffix('/points'),registered)

    def test_dock_exports(self):
        with tempfile.TemporaryDirectory() as tmp:
            for mode in ('check','beside','pad'):
                dest,world,_=build_world('dock',tmp,world='lab',dock_start=mode)
                self.assertEqual(world,'lab')
                self.assertTrue(dest.exists())
                text=(Path(tmp)/'bridge.yaml').read_text()
                self.assertIn('/quad/landing/image',text)
                self.assertEqual(text.count('ros_topic_name: "/clock"'),1)
                self.assertEqual('/car/actuator/' in text,mode!='check')
