"""从实际地面碰撞和场景位姿核对区域表、ENU 原点与说明中的坐标。"""
import itertools
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from terrain.base.build import with_bounds


ROOT = Path(__file__).resolve().parents[1]


def world(name):
    return ET.parse(ROOT / "worlds" / (name + ".sdf")).find("world")


def ground_bounds(scene):
    """取局部场景零高或以下的水平支撑盒，运河使用两岸和河床拼成的范围。"""
    boxes = []
    for collision in scene.iter("collision"):
        size = collision.findtext("geometry/box/size")
        if size is None:
            continue
        w, h, depth = map(float, size.split())
        x, y, z, roll, pitch, yaw = map(float, collision.findtext("pose", "0 0 0 0 0 0").split())
        if z + depth/2 <= 0 and roll == pitch == yaw == 0:
            boxes.append((x-w/2, y-h/2, x+w/2, y+h/2))
    return [op(values) for op, values in zip((min, min, max, max), zip(*boxes), strict=True)]


class TestRegions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        zones = json.loads((ROOT / "maps/zones.json").read_text(encoding="utf8"))
        cls.zones = {z["id"]: z for z in zones}
        cls.full = world("qinglan")

    def test_tile_union_and_overlay(self):
        zones = [z for name, z in self.zones.items() if name != "network"]
        self.assertEqual(len(zones), 12)
        self.assertEqual(sum(z["w"]*z["h"] for z in zones), 4_680_000)
        network = self.zones["network"]
        self.assertEqual(network["lower_left"]+network["upper_right"], [-1200,-900,1200,900])
        for z in self.zones.values():
            self.assertEqual(with_bounds(z), z)
        for a,b in itertools.combinations(zones,2):
            self.assertTrue(any(a["upper_right"][i] <= b["lower_left"][i]
                                or b["upper_right"][i] <= a["lower_left"][i] for i in (0,1)),
                            (a["id"],b["id"]))

    def test_local_floors_and_global_model_poses(self):
        for local in sorted((ROOT / "worlds").glob("*.sdf")):
            name = local.stem
            if name.startswith("demo_") or name in ("bench","starter","qinglan"):
                continue
            with self.subTest(scene=name):
                region = self.zones["highlands" if name in ("course","cave") else name]
                scene = world(name)
                model = "ridge_road" if name == "highlands" else name
                for root, origin in ((scene,[0,0]), (self.full,[region["x"],region["y"]])):
                    pose = root.findtext("model[@name='" + model + "']/pose")
                    self.assertEqual(list(map(float,pose.split())), origin+[0,0,0,0])
                offset = [region["x"],region["y"]]*2
                actual = [a+b for a,b in zip(ground_bounds(scene),offset,strict=True)]
                self.assertEqual(actual, region["lower_left"]+region["upper_right"])

    def test_calibration_worlds(self):
        for name, local in (("starter",[-60,-45,60,45]), ("bench",[-12,-9,12,9])):
            self.assertNotIn(name, self.zones)
            self.assertEqual(ground_bounds(world(name)), local)

    def test_documented_coordinates(self):
        rows = (ROOT / "docs/MAP.md").read_text(encoding="utf8").splitlines()
        def pair(x,y):
            return f"({x:g}, {y:g})"
        for z in self.zones.values():
            if z["id"] == "network":
                continue
            expected = [pair(*z["lower_left"]), pair(z["x"],z["y"]), pair(*z["upper_right"])]
            self.assertTrue(any(z["label"] in line and "`"+z["id"]+"`" in line
                                and all(p in line for p in expected) for line in rows), z["id"])

    def test_guide_boundaries(self):
        # 检查 HTML 中换算器使用的坐标和标注，避免地图重建后指南仍显示旧值。
        html = (ROOT / "青岚仿真指南.html").read_text(encoding="utf8")
        for name, spec in self.zones.items():
            if name=='network':
                continue
            row = next(line for line in html.splitlines() if f'data-geo="{name}"' in line)
            for k in ('x','y','w','h'):
                self.assertIn(f'data-{k}="{spec[k]:g}"',row)
            for x,y in (spec['lower_left'],(spec['x'],spec['y']),spec['upper_right']):
                self.assertIn(f"({x:g}, {y:g})",row)
