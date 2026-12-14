"""验证八款模型的统一预览使用实际 SDF 几何、传感器和关节。"""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree as ET

from fleet.legged import presets
from tools.preview import FILES, ROOT, parse


class FleetPreviewTest(unittest.TestCase):
    def test_all_eight_embedded_from_sdf(self):
        with tempfile.TemporaryDirectory() as folder:
            html = Path(folder, "preview.html")
            subprocess.run([sys.executable, "-B", str(ROOT / "tools/preview.py"), "-o", str(html)],
                           cwd=folder, check=True, capture_output=True)
            source = html.read_text(encoding="utf-8")
        models, _ = json.JSONDecoder().raw_decode(source.split("const models=", 1)[1])
        self.assertEqual({m["id"] for m in models},
                         {"ql_car", "ql_plane", "ql_quad", "qinglan_rover",
                          "ql_sedan", "ql_offroad", "ql_humanoid", "ql_quadruped"})
        self.assertEqual(len(models), 8)
        for item, key in zip(models, FILES):
            with self.subTest(key=key):
                model = ET.parse(ROOT / "models" / key / "model.sdf").find("model")
                self.assertEqual(item["id"], model.get("name"))
                for prop, child in (("parts", "visual"), ("hulls", "collision"), ("sensors", "sensor")):
                    self.assertEqual(len(item[prop]), len(model.findall("link/" + child)))
                self.assertEqual([s["id"] for s in item["sensors"]],
                                 [s.get("name") for s in model.findall("link/sensor")])
                self.assertAlmostEqual(item["mass"], sum(float(m.text) for m in model.findall("link/inertial/mass")))
                if key in ("ql_humanoid", "ql_quadruped"):
                    actuators = {l["joint"]: l["limits"] for l in item["links"] if "axis" in l}
                    self.assertEqual(len(actuators), 26 if key == "ql_humanoid" else 12)
                    poses = presets(key[3:])
                    self.assertEqual(set(item["presets"]), set(poses))
                    for pose, target in poses.items():
                        angles = item["presets"][pose]
                        self.assertEqual(set(angles), set(target))
                        for joint, angle in angles.items():
                            self.assertAlmostEqual(math.radians(angle), target[joint])
                            lo, hi = actuators[joint]
                            self.assertTrue(lo <= angle <= hi)

    def test_joint_tree_and_axis(self):
        for key in FILES:
            with self.subTest(key=key):
                path = ROOT / "models" / key / "model.sdf"
                links = parse(path)["links"]
                by_name = {link["id"]: link for link in links}
                for j in ET.parse(path).findall("model/joint"):
                    link = by_name[j.findtext("child")]
                    self.assertGreaterEqual(link["base"], 0)
                    self.assertEqual(links[link["base"]]["id"], j.findtext("parent"))
                    self.assertEqual(link["joint"], j.get("name"))
                    if j.get("type") == "revolute":
                        self.assertAlmostEqual(math.hypot(*link["axis"]), 1)
                        for i, limit in enumerate(("lower", "upper")):
                            angle = float(j.findtext("axis/limit/" + limit))
                            self.assertAlmostEqual(link["limits"][i], math.degrees(angle), places=4)
                        if key in ("ql_humanoid", "ql_quadruped", "ql_sedan", "ql_offroad"):
                            for a, b in zip(link["pivot"], link["center"]):
                                self.assertAlmostEqual(a, b)
                if key in ("ql_sedan", "ql_offroad"):
                    self.assertEqual(links[by_name["tire_fl"]["base"]]["joint"], "steer_left")

    def test_reject_cycle_before_browser_render(self):
        doc = ET.parse(ROOT / "models/ql_sedan/model.sdf")
        steering = doc.find("model/joint[@name='steer_left']")
        steering.find("parent").text = "tire_fl"
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "model.sdf")
            doc.write(path, encoding="utf-8", xml_declaration=True)
            with self.assertRaisesRegex(ValueError, "环路"):
                parse(path)

    def test_rover_mount_and_sector_changes_follow_input(self):
        # 将相机改为向左并缩窄视场，检查投影沿机身 Y 正向且水平左轴随之转动。
        doc = ET.parse(ROOT / "models/qinglan_rover/model.sdf")
        camera = doc.find(".//sensor[@type='rgbd_camera']")
        camera.find("pose").text = f"0.2 0.05 0.32 0 0 {math.pi / 2}"
        camera.find("camera/horizontal_fov").text = "1.2"
        doc.find(".//plugin/wheel_radius").text = "0.13"
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "model.sdf")
            doc.write(path, encoding="utf-8", xml_declaration=True)
            rover = parse(path)
        self.assertEqual(rover["axle"]["wheel_radius"], 0.13)
        spec = next(d for d in rover["sensors"] if d["id"] == camera.get("name"))
        self.assertEqual(spec["center"], [0.2, 0.05, 0.32])
        self.assertEqual(spec["direction"], [0, 1, 0])
        self.assertEqual(spec["left"], [-1, 0, 0])
        self.assertEqual(spec["sector"], [-0.6, 0.6])


if __name__ == "__main__":
    unittest.main()
