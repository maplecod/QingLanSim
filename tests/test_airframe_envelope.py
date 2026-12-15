"""检查原生 Harmonic 动态 SDF 的静态筛查模型，不连接飞控和仿真器。"""
from contextlib import redirect_stdout
import io
import json
import math
import unittest
from unittest.mock import patch

from fleet.assemble import vehicle_model
from tools import check_airframe as screen


QUAD = dict(max_horizontal=20.0, max_acceleration=5.0, tilt_limit_deg=45.0)
PLANE = dict(max_airspeed=60.0, roll_limit_deg=40.0)


class AirframeEnvelope(unittest.TestCase):
    def test_quad_uses_all_links_and_motor_limits(self):
        model = vehicle_model("quad")
        g = screen.gravity("quad")
        result = screen.quad_screen(model, QUAD, g)
        mass = sum(float(x.text) for x in model.findall("link/inertial/mass"))
        motors = model.findall("plugin[motorConstant]")
        thrust = sum(float(m.findtext("motorConstant")) * float(m.findtext("maxRotVelocity"))**2
                     for m in motors)
        self.assertEqual(len(motors), 4)
        self.assertAlmostEqual(result["mass_kg"], mass)
        self.assertAlmostEqual(result["static_thrust_n"], thrust)
        self.assertAlmostEqual(result["weight_n"], mass*g)
        self.assertAlmostEqual(result["rotor_drag_bound_n"], 6.45, places=2)
        self.assertAlmostEqual(result["thrust_bound_n"], 29.17, places=2)
        self.assertAlmostEqual(result["tilt_bound_deg"], 43.51, places=2)
        self.assertTrue(result["within_bounds"])

    def test_quad_bounds_respond_to_velocity_and_tilt(self):
        model = vehicle_model("quad")
        g = screen.gravity("quad")
        tight = screen.quad_screen(model, dict(QUAD, tilt_limit_deg=30), g)
        slow = screen.quad_screen(model, dict(QUAD, max_horizontal=10), g)
        self.assertFalse(tight["within_bounds"])
        self.assertAlmostEqual(slow["rotor_drag_bound_n"] * 2, tight["rotor_drag_bound_n"])
        for item in model.findall("plugin/rotorDragCoefficient"):
            item.text = "0"
        ideal = screen.quad_screen(model, QUAD, g)
        self.assertAlmostEqual(ideal["thrust_bound_n"], ideal["mass_kg"] * math.hypot(g, 5))
        self.assertAlmostEqual(ideal["tilt_bound_deg"], math.degrees(math.atan2(5, g)))

    def test_plane_level_and_bank_force_balance(self):
        model = vehicle_model("plane")
        g = screen.gravity("plane")
        result = screen.plane_screen(model, PLANE, g)
        mass = sum(float(x.text) for x in model.findall("link/inertial/mass"))
        self.assertAlmostEqual(result["mass_kg"], mass)
        self.assertAlmostEqual(result["dynamic_pressure_pa"], 0.5*1.2041*60**2)
        self.assertAlmostEqual(result["max_drag_area_m2"] * result["dynamic_pressure_pa"],
                               result["static_thrust_n"])
        level, turn = result["cases"]
        self.assertAlmostEqual(level["lift_n"], mass*g)
        self.assertAlmostEqual(turn["lift_n"] * math.cos(math.radians(40)), mass*g)
        self.assertAlmostEqual(level["drag_n"], 13.36, places=2)
        self.assertAlmostEqual(turn["drag_n"], 14.51, places=2)
        for row in result["cases"]:
            self.assertTrue(row["linear_model_valid"])
            self.assertAlmostEqual(row["static_minus_drag_n"] + row["drag_n"], result["static_thrust_n"])

    def test_plane_thrust_is_read_from_model_and_can_show_deficit(self):
        model = vehicle_model("plane")
        motor = model.find("plugin[motorConstant]")
        g = screen.gravity("plane")
        result = screen.plane_screen(model, PLANE, g)
        thrust = float(motor.findtext("motorConstant")) * float(motor.findtext("maxRotVelocity"))**2
        self.assertAlmostEqual(result["static_thrust_n"], thrust)
        # 只改变本测试生成的内存副本，验证不足时保留差额的负号。
        motor.find("maxRotVelocity").text = str(float(motor.findtext("maxRotVelocity"))/2)
        weak = screen.plane_screen(model, PLANE, g)
        self.assertAlmostEqual(weak["static_thrust_n"], thrust/4)
        self.assertLess(weak["cases"][0]["static_minus_drag_n"], 0)

    def test_no_linear_extrapolation_past_stall(self):
        result = screen.plane_screen(vehicle_model("plane"), dict(PLANE, max_airspeed=1),
                                     screen.gravity("plane"))
        for row in result["cases"]:
            self.assertFalse(row["linear_model_valid"])
            self.assertIsNone(row["drag_n"])
            self.assertIsNone(row["static_minus_drag_n"])

    def test_invalid_sdf_rejected(self):
        for kind, limits, function, key in (
                ("plane", PLANE, screen.plane_screen, "plugin/air_density"),
                ("plane", PLANE, screen.plane_screen, "link/inertial/mass"),
                ("quad", QUAD, screen.quad_screen, "plugin/motorConstant")):
            with self.subTest(kind=kind, key=key):
                model = vehicle_model(kind)
                model.find(key).text = "nan"
                with self.assertRaises(ValueError):
                    function(model, limits, screen.gravity(kind))

    def test_configuration_and_json(self):
        from fleet.flight_limits import load_limits
        limits = load_limits()
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(screen.main(["--json"]), 0)
        data = json.loads(out.getvalue())
        self.assertEqual(data["quad"]["speed_m_s"], limits["quad"]["max_horizontal"])
        self.assertEqual(data["plane"]["speed_m_s"], limits["plane"]["max_airspeed"])
        self.assertEqual(data["plane"]["cases"][1]["bank_deg"], limits["plane"]["roll_limit_deg"])
        self.assertIn("未验证", data["scope"])
        self.assertIn("未做力矩配平", data["plane_assumption"])

    def test_command_reports_problem(self):
        with patch.object(screen, "audit", side_effect=ValueError("无效模型")), \
                patch.object(screen.sys, "stderr", io.StringIO()) as err:
            self.assertEqual(screen.main([]), 1)
            self.assertIn("无效模型", err.getvalue())


if __name__ == "__main__":
    unittest.main()
