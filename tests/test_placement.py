"""检查出生位置和起步直线在场景中是否被静态障碍占用。"""
import unittest
import xml.etree.ElementTree as ET
from tools.preview import geometry, bounds, matrix, pose
from fleet.assemble import ROOT, NAME, DEFAULT_SCENE


class TestPlacement(unittest.TestCase):
    def probe(self, kind, area):
        w = ET.parse(ROOT/'worlds'/f'demo_{kind}.sdf').find('world')
        origin = pose(w.find(f"model[@name='{NAME[kind]}']"))
        scene = w.find(f"model[@name='{DEFAULT_SCENE[kind]}']")
        self.assertEqual(pose(scene), [0.]*6)
        self.assertEqual(origin[3:], [0.]*3)
        zone = [(centre+a,centre+b) for centre,(a,b) in zip(origin,area)]
        for link in scene.findall('link'):
            self.assertEqual(pose(link), [0.]*6)
            for collision in link.findall('collision'):
                box = list(bounds(geometry(kind,0,matrix(pose(link)),collision)))
                # 使用保守轴对齐包围盒，任意一维分离即无重叠。
                self.assertTrue(any(a > y or b < x for (a,b),(x,y) in zip(box,zone)),
                                (collision.get('name'),box,zone))

    def test_car_lane(self):
        self.probe('car',[(-.30, 83.),(-.401,.401),(-.015,.81)])

    def test_runway(self):
        self.probe('plane',[(-.60,1030.),(-1.,1.),(-.165,1.5)])

    def test_helipad(self):
        self.probe('quad',[(-1.,1.),(-1.,1.),(-.24,20.)])
