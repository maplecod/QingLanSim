"""离线检查 Noetic 的可选 MAVROS 集成，不启动真实 MAVLink 端点。"""
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from ros1 import classic, flight

if __package__:
    from .test_classic_flight import px4_fixture
else:
    from test_classic_flight import px4_fixture


class ClassicMavros(unittest.TestCase):
    def test_generation_preserves_payload(self):
        for kind in ("quad", "plane", "dock"):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                px4 = Path(tmp) / "PX4"
                out = Path(tmp) / "sim"
                aircraft = "quad" if kind == "dock" else kind
                px4_fixture(px4, aircraft)
                build = px4 / "build/px4_sitl_default"
                for part in ("bin/px4", "build_gazebo-classic/libgazebo_mavlink_interface.so",
                             "etc/init.d-posix/rcS",
                             "etc/init.d-posix/airframes/10016_gazebo-classic_" + flight.AIRFRAMES[aircraft]):
                    (build / part).parent.mkdir(exist_ok=True, parents=True)
                    (build / part).touch()
                (build / "bin/px4").chmod(0o755)
                args = NS(kind=kind, start="beside" if kind == "dock" else None,
                          px4=px4, no_px4=False, world=None, spawn=None, spawn_map=None,
                          headless=True, qr=kind == "dock", rviz=False, pad_distance=None,
                          no_map_tf=False, config=None, overview=False, generate_only=out)
                classic.generate(args, out)
                self.assertNotIn("mavros", (out/"classic.launch").read_text(encoding="utf8"))
                before = [(out/name).read_bytes() for name in ("sim.world", "coordinates.json")]
                args.mavros = True
                args.fcu_url = "udp://:14940@127.0.0.1:14980" if kind == "plane" else None
                with patch.object(classic, "check_mavros") as check, redirect_stdout(io.StringIO()):
                    self.assertEqual(classic.launch(args, out), 0)
                    check.assert_not_called()
                self.assertEqual(before, [(out/name).read_bytes() for name in ("sim.world", "coordinates.json")])
                launch = ET.parse(str(out/"classic.launch"))
                node = launch.find("node[@name='qinglan_px4']")
                self.assertIn(str(out.resolve()), node.get("args"))
                self.assertTrue((out/"flight_limits.json").is_file())
                includes = [n for n in launch.findall("include")
                            if n.get("file") == "$(find mavros)/launch/px4.launch"]
                self.assertEqual(len(includes), 1)
                self.assertEqual({arg.get("name"): arg.get("value") for arg in includes[0]},
                                 {"fcu_url": args.fcu_url or "udp://:14540@127.0.0.1:14580", "gcs_url": ""})
                expected = {"qinglan_px4", "qinglan_frames"}
                if kind == "dock":
                    expected.update({"qinglan_ground", "qinglan_pad_reader"})
                self.assertEqual({node.get("name") for node in launch.iter("node")}, expected)

    def test_incompatible_modes_and_malformed_url(self):
        for kind, mode, disabled in [("rover", None, False), ("map", None, False), ("fleet", None, False),
                                     ("dock", "check", False), ("plane", None, True), ("quad", None, True)]:
            args = NS(kind=kind, start=mode, no_px4=disabled, mavros=True)
            with self.subTest(kind=kind), self.assertRaisesRegex(ValueError, "--mavros"):
                classic.mavros_url(args)
        for url in ("", "  ", "$(env PORT)", "udp://:14540@\n127.0.0.1:14580"):
            with self.subTest(url=url), self.assertRaisesRegex(ValueError, "--fcu-url"):
                classic.mavros_url(NS(kind="quad", start=None, no_px4=False, mavros=True, fcu_url=url))
        with self.assertRaisesRegex(ValueError, "--mavros"):
            classic.mavros_url(NS(mavros=False, fcu_url=classic.SITL_FCU_URL))

    def test_runtime_dependencies(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(classic.subprocess, "run") as run:
            missing = NS(returncode=1, stdout="")
            found = NS(returncode=0, stdout=tmp + "\n")
            run.return_value = missing
            with self.assertRaisesRegex(RuntimeError, "mavros"):
                classic.check_mavros()
            run.return_value = found
            with self.assertRaisesRegex(RuntimeError, "px4.launch"):
                classic.check_mavros()
            (Path(tmp) / "launch").mkdir()
            (Path(tmp) / "launch/px4.launch").touch()
            run.side_effect = [found, missing]
            with self.assertRaisesRegex(RuntimeError, "mavros_msgs"):
                classic.check_mavros()
            run.side_effect = [found, found]
            classic.check_mavros()
            self.assertEqual(run.call_args[0][0], ["rospack", "find", "mavros_msgs"])


if __name__ == "__main__":
    unittest.main()
