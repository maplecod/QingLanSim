"""Classic 飞控离线装配检查。使用最小接口样例，不替代 PX4 在线飞行验收。"""
import ast
import os
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

from fleet import plane, quad
from ros1 import flight
from ros1.sensors import convert_sensors


def qinglan_model(kind):
    body = (quad if kind == "quad" else plane).build()
    ET.SubElement(body, "pose").text = "20 18 0.25 0 0 0.5"
    for node in body.findall("plugin"):
        body.remove(node)
    for link in body.findall("link"):
        for sensor in link.findall("sensor"):
            if sensor.get("type") not in ("camera", "gpu_lidar"):
                link.remove(sensor)
    convert_sensors(body, kind)
    return body


def px4_fixture(root, kind):
    name = flight.AIRFRAMES[kind]
    base = root / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models" / name
    base.mkdir(parents=True, exist_ok=True)
    path = base / (name + ".sdf")
    doc = ET.Element("sdf", version="1.6")
    air = ET.SubElement(doc, "model", name=name)
    body = ET.SubElement(air, "link", name="base_link")
    ET.SubElement(body, "collision", name="old_body")
    ET.SubElement(body, "visual", name="old_visual")
    ET.SubElement(ET.SubElement(body, "inertial"), "mass").text = "1.5"
    ET.SubElement(ET.SubElement(air, "include"), "uri").text = "model://gps"
    ET.SubElement(air, "plugin", filename="libgazebo_imu_plugin.so", name="imu")
    mav = ET.SubElement(air, "plugin", filename="libgazebo_mavlink_interface.so", name="mavlink")
    ET.SubElement(mav, "mavlink_tcp_port").text = "4560"
    controls = ET.SubElement(mav, "control_channels")
    for i in range(4 if kind == "quad" else 1):
        n = "rotor_" + str(i)
        ET.SubElement(air, "link", name=n)
        motor = ET.SubElement(air, "plugin", filename="libgazebo_motor_model.so", name=n)
        ET.SubElement(motor, "linkName").text = n
        ET.SubElement(motor, "motorNumber").text = str(i)
        ET.SubElement(ET.SubElement(controls, "channel"), "input_index").text = str(i)
    if kind == "plane":
        ET.SubElement(air, "link", name="left_aileron")
        joint = ET.SubElement(air, "joint", name="aileron_joint", type="revolute")
        ET.SubElement(joint, "child").text = "left_aileron"
        ET.SubElement(ET.SubElement(controls, "channel"), "joint_name").text = "plane::aileron_joint"
    ET.ElementTree(doc).write(str(path))
    return path


class ClassicAircraft(unittest.TestCase):
    def test_payload_and_px4_controls(self):
        with tempfile.TemporaryDirectory() as tmp:
            for kind in ("quad", "plane"):
                original = qinglan_model(kind)
                px4 = px4_fixture(Path(tmp), kind)
                before = px4.read_bytes()
                flight.attach_px4(original, kind, tmp)
                self.assertEqual(before, px4.read_bytes())
                self.assertEqual(original.get("name"), "ql_" + kind)
                self.assertEqual(original.findtext("pose"), "20 18 0.25 0 0 0.5")
                self.assertEqual(original.findtext("link[@name='base_link']/inertial/mass"), "1.5")
                self.assertEqual(original.findtext("include/uri"), "model://gps")
                self.assertIsNone(original.find("link/collision[@name='old_body']"))
                self.assertIsNone(original.find("link/visual[@name='old_visual']"))
                self.assertTrue(original.findall("link[@name='base_link']/collision"))
                self.assertEqual(len(original.findall("plugin[@filename='libgazebo_mavlink_interface.so']")), 1)
                self.assertFalse(any(p.get("filename").startswith("gz-sim") for p in original.iter("plugin")))
                if kind == "quad":
                    rays = original.findall("link/sensor/plugin[@filename='libqinglan_ray.so']")
                    self.assertEqual({p.findtext("pointsTopic") for p in rays},
                                     {"/quad/lidar/up/points", "/quad/lidar/down/points"})
                    self.assertEqual(original.findtext("link/sensor/plugin/imageTopicName"),
                                     "/quad/landing/image")
                else:
                    self.assertEqual(original.findtext("plugin/control_channels/channel/joint_name"),
                                     "ql_plane::aileron_joint")
                    self.assertEqual(original.findtext("link[@name='gimbal_pitch_link']/sensor/plugin/imageTopicName"),
                                     "/plane/gimbal/image")
                    self.assertTrue(original.findall("link[@name='left_aileron']/visual"))
                    self.assertTrue(original.findall("link[@name='CenterWheel']/collision"))
                    self.assertEqual(original.findtext("joint[@name='gimbal_pitch']/parent"), "gimbal_yaw_link")

    def test_bad_or_missing_donor_keeps_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            body = qinglan_model("quad")
            before = ET.tostring(body)
            with self.assertRaisesRegex(ValueError, "gazebo-classic"):
                flight.attach_px4(body, "quad", tmp)
            path = px4_fixture(Path(tmp), "quad")
            contents = path.read_text(encoding="utf8")
            path.write_text(contents.replace("4560", "4565"), encoding="utf8")
            with self.assertRaisesRegex(ValueError, "4560"):
                flight.attach_px4(body, "quad", tmp)
            self.assertEqual(ET.tostring(body), before)

    def test_local_build_and_environment(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            px4_fixture(root, "quad")
            build = root / "build/px4_sitl_default"
            for path in ("etc/init.d-posix/airframes/10016_gazebo-classic_iris", "etc/init.d-posix/rcS",
                         "build_gazebo-classic/libgazebo_mavlink_interface.so", "bin/px4"):
                (build / path).parent.mkdir(parents=True, exist_ok=True)
                (build / path).touch()
            (build / "bin/px4").chmod(0o755)
            env = {"PX4_SYS_AUTOSTART": "4001", "PX4_SIMULATOR": "gz", "GAZEBO_PLUGIN_PATH": "my_plugins"}
            (build / "etc/init.d-posix/rcS").write_bytes(b". ${R}etc/init.d/rc.vehicle_setup\n")
            folder = root / "output"
            cmd, cwd, result = flight.px4_runtime(root, "quad", env, folder)
            self.assertEqual(cwd, folder / "sitl_quad")
            self.assertFalse((build / "qinglan_sitl").exists())
            self.assertIn("MPC_XY_VEL_MAX 20 fail", (cwd / "rc.ql").read_text(encoding="utf8"))
            self.assertIn("-d", cmd)
            self.assertTrue(cwd.is_dir())
            self.assertEqual(cmd[:2], [str(build / "bin/px4"), str(build / "etc")])
            self.assertEqual(result["PX4_SIM_MODEL"], "gazebo-classic_iris")
            self.assertNotIn("PX4_SYS_AUTOSTART", result)
            self.assertNotIn("PX4_SIMULATOR", result)
            self.assertEqual(env["PX4_SYS_AUTOSTART"], "4001")
            self.assertIn("my_plugins", result["GAZEBO_PLUGIN_PATH"].split(os.pathsep))

    def test_noetic_python_syntax(self):
        ast.parse(Path(flight.__file__).read_text(encoding="utf8"), feature_version=8)
