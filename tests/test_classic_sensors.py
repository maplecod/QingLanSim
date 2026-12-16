"""Gazebo Classic 感知载荷离线检查，直接从实际载具及 TOML 生成。"""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from fleet.assemble import vehicle_model
from fleet.sensors import load_config as car_config
from qinglan_rover.configure import load_config as rover_config
from ros1.sensors import convert_sensors


ROOT = Path(__file__).resolve().parents[1]


class ClassicSensors(unittest.TestCase):
    def test_ground_channels_and_extrinsics(self):
        for kind, file, load in (("rover", "rover", rover_config),
                                 ("rover", "multi", rover_config),
                                 ("car", "car", car_config)):
            cfg_file = ROOT / "config" / (file + ".toml")
            config = load(cfg_file)
            model = vehicle_model(kind, cfg_file)
            old = {s.get("name"): (s.findtext("pose"), s.findtext("update_rate"))
                   for s in model.findall("link/sensor")}
            convert_sensors(model, kind, config)
            imu = model.find("link/sensor[@name='body_imu']")
            self.assertEqual(imu.get("type"), "imu")
            self.assertEqual(imu.find("plugin").get("filename"), "libgazebo_ros_imu_sensor.so")
            self.assertEqual(imu.findtext("plugin/topicName"), f"/{kind}/imu")
            self.assertEqual(imu.findtext("plugin/frameName"), "base_link")
            for device in config["sensors"]:
                name, prefix = device["name"], device["topic"]
                with self.subTest(file=file, device=name):
                    s = model.find("link/sensor[@name='%s']" % name)
                    self.assertEqual((s.findtext("pose"), s.findtext("update_rate")), old[name])
                    self.assertIsNone(s.find("gz_frame_id"))
                    self.assertIsNone(s.find("topic"))
                    plugin = s.find("plugin")
                    self.assertEqual(plugin.findtext("frameName"), device.get("optical", name))
                    if device["kind"] == "depth":
                        self.assertEqual(s.get("type"), "depth")
                        self.assertEqual(plugin.get("filename"), "libgazebo_ros_openni_kinect.so")
                        self.assertEqual(plugin.findtext("imageTopicName"), prefix + "/image")
                        self.assertEqual(plugin.findtext("depthImageTopicName"), prefix + "/depth_image")
                        self.assertEqual(plugin.findtext("cameraInfoTopicName"), prefix + "/camera_info")
                        self.assertNotEqual(plugin.findtext("pointCloudTopicName"), prefix + "/points")
                        self.assertIsNone(s.find("camera/optical_frame_id"))
                        continue
                    self.assertEqual(s.get("type"), "ray")
                    self.assertEqual(plugin.get("filename"), "libqinglan_ray.so")
                    self.assertIsNone(s.find("lidar"))
                    for axis in ("horizontal", "vertical"):
                        count = s.findtext("ray/scan/%s/samples" % axis)
                        self.assertEqual(int(count), device[axis + "_samples"])
                    radar = device["kind"] == "mmwave"
                    self.assertEqual(plugin.findtext("pointsTopic"),
                                     prefix + ("/raw" if radar else "/points"))
                    scan = not radar and device["vertical_samples"] == 1
                    self.assertEqual(plugin.findtext("scanTopic"), prefix + "/scan" if scan else None)

    def test_air_payload_preserves_flight_devices(self):
        for kind, prefix, frame in (("quad", "/quad/landing", "quad_landing_optical"),
                                    ("plane", "/plane/gimbal", "plane_gimbal_optical")):
            model = vehicle_model(kind)
            others = [s for s in model.findall("link/sensor")
                      if s.get("type") not in {"gpu_lidar", "camera"}]
            original = [ET.tostring(s) for s in others]
            convert_sensors(model, kind)
            self.assertTrue(original)
            self.assertEqual(original, [ET.tostring(s) for s in others])
            camera = model.find("link/sensor[@type='camera']/plugin")
            self.assertEqual(camera.get("filename"), "libgazebo_ros_camera.so")
            self.assertEqual(camera.findtext("frameName"), frame)
            self.assertEqual(camera.findtext("imageTopicName"), prefix + "/image")
            self.assertEqual(camera.findtext("cameraInfoTopicName"), prefix + "/camera_info")
            rays = model.findall("link/sensor[@type='ray']/plugin")
            expected = {"/quad/lidar/up/points", "/quad/lidar/down/points"} if kind == "quad" else set()
            self.assertEqual({p.findtext("pointsTopic") for p in rays}, expected)
            self.assertTrue(all(p.find("scanTopic") is None for p in rays))
