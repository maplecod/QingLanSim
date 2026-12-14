"""ROS Noetic 降落板节点离线验收，用 ROS 1 消息字段和可控单调时钟。"""
from concurrent.futures import Future
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from ros1.pad_reader import Reader, detector_for


def message(name, **fields):
    return type(name, (NS,), {"__init__": lambda self, **kw: NS.__init__(
        self, **{k: make() for k, make in fields.items()}, **kw)})


def header(t):
    return NS(frame_id="quad_landing_optical", stamp=NS(to_nsec=lambda: t))


class ClassicPad(unittest.TestCase):
    def setUp(self):
        modules = {
            "std_msgs.msg": NS(**{n: message(n) for n in ("Bool", "String", "Int32")}),
            "geometry_msgs.msg": NS(PolygonStamped=message("PolygonStamped", polygon=NS),
                                    Point32=message("Point32"), PointStamped=message("PointStamped", point=NS),
                                    PoseStamped=message("PoseStamped", pose=lambda: NS(position=NS(), orientation=NS()))),
            "sensor_msgs.msg": NS(Image=message("Image"), CameraInfo=message("CameraInfo")),
        }
        self.ros = Mock()
        self.ros.Publisher.side_effect = lambda topic, cls, **kw: Mock()
        self.detect = Mock(return_value=([np.array([[8, 8], [56, 8], [56, 56], [8, 56]])], [0], []))
        self.worker = Mock()
        self.now = 1.
        self.clock = patch("tools.read_pad.time.monotonic", side_effect=lambda: self.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        with patch.dict(sys.modules, modules):
            self.reader = Reader(self.ros, self.worker, NS(error=RuntimeError), self.detect,
                                 "/quad/landing/image", "/quad/landing/camera_info", .5)
        self.addCleanup(self.reader.close)
        self.image = NS(header=header(100), height=64, width=64, encoding="mono8", data=bytes(4096), step=64)
        self.cam = NS(header=header(100), height=64, width=64, K=[55,0,32,0,55,32,0,0,1],
                      D=[0.]*5, distortion_model="plumb_bob")

    def deliver(self):
        job = Future()
        self.worker.submit.return_value = job
        self.reader.receive(self.image)
        func, img, info = self.worker.submit.call_args[0]
        try:
            job.set_result(func(img, info))
        except Exception as exc:
            job.set_exception(exc)
        self.reader.poll()

    def latest(self, name):
        return self.reader.pubs[name].publish.call_args[0][0]

    def test_pose_and_dropouts(self):
        topics = {args[0] for args, _ in self.ros.Publisher.call_args_list}
        self.assertEqual(topics, {"/quad/landing/" + key for key in
                                  ("visible", "qr", "marker_id", "corners", "center_px", "pose", "pose_valid")})
        self.reader.camera(self.cam)
        with patch("tools.read_pad.estimate", return_value=dict(position_m=[0.,0.,1.],
                                                               orientation_xyzw=[1.,0.,0.,0.])) as solve:
            self.deliver()
        K, D = solve.call_args[0][2]
        np.testing.assert_equal(K.ravel(), self.cam.K)
        np.testing.assert_equal(D, self.cam.D)
        self.assertEqual(self.latest("marker_id").data, 0)
        self.assertTrue(self.latest("pose_valid").data)
        self.assertEqual(self.latest("qr").data, "QL-PAD-01")
        self.assertIs(self.latest("pose").header, self.image.header)
        self.assertEqual(self.latest("pose").pose.position.z, 1.)
        self.assertEqual(self.latest("center_px").point.x, 32.)
        self.now += .51
        self.reader.poll()
        self.assertFalse(self.latest("visible").data)
        self.assertFalse(self.latest("pose_valid").data)
        self.assertEqual(self.latest("marker_id").data, -1)
        self.reader.pubs["pose"].publish.assert_called_once()

    def test_invalid_images_and_missing_intrinsics(self):
        self.deliver()
        self.assertTrue(self.latest("visible").data)
        self.assertFalse(self.latest("pose_valid").data)
        self.image.data = b""
        self.deliver()
        self.assertFalse(self.latest("visible").data)
        self.ros.logwarn_throttle.assert_called_once()
        self.reader.pubs["pose"].publish.assert_not_called()

    def test_reset_and_expired_job(self):
        self.reader.camera(self.cam)
        old, replacement = Future(), Future()
        self.worker.submit.side_effect = [old, replacement]
        self.reader.receive(self.image)
        self.image.header = header(20)
        self.reader.receive(self.image)
        self.assertTrue(old.cancelled())
        self.assertIsNone(self.reader.info)
        replacement.set_result({"marker_id": 31})
        self.now += 1.
        self.reader.poll()
        self.assertFalse(self.latest("visible").data)

    def test_legacy_aruco_dictionary(self):
        ar = NS(Dictionary_get=Mock(return_value="test"), DICT_6X6_50=8,
                DetectorParameters_create=NS, CORNER_REFINE_SUBPIX=1, detectMarkers=Mock())
        detector_for(NS(aruco=ar))("gray")
        ar.Dictionary_get.assert_called_once_with(8)
        self.assertEqual(ar.detectMarkers.call_args[0], ("gray", "test"))
