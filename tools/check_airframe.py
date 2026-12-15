#!/usr/bin/env python3
"""只读检查青岚 Harmonic 动态 SDF 的一阶力平衡，不启动 Gazebo 或 PX4。"""
import argparse
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(ROOT))
    sys.dont_write_bytecode = True

from fleet.assemble import DEFAULT_SCENE, vehicle_model


def _number(node, key, positive=True):
    value = float(node.findtext(key, "nan"))
    if not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"SDF 的 {key} 缺失或无效")
    return value


def _vector(node, key):
    values = tuple(map(float, node.findtext(key, "").split()))
    if len(values) != 3 or not all(map(math.isfinite, values)):
        raise ValueError(f"SDF 的 {key} 必须为三维有限向量")
    return values


def gravity(kind):
    path = ROOT/"worlds"/(DEFAULT_SCENE[kind] + ".sdf")
    world = ET.parse(path).find("world")
    if world is None:
        raise ValueError(f"没有找到场景 {path}")
    x, y, z = _vector(world, "gravity")
    if x or y or z >= 0:
        raise ValueError("此筛查假设重力沿世界坐标的负 Z 轴")
    return -z


def _model_data(model, count):
    # 包含机轮、云台、桨叶等所有独立刚体，不能只取 base_link。
    mass = math.fsum(_number(link, "inertial/mass") for link in model.findall("link"))
    motors = model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    if mass <= 0 or model.find("model") is not None or len(motors) != count:
        raise ValueError(f"需要有效的单层 SDF 和 {count} 个电机插件")
    if any(m.findtext("motorType") != "velocity" for m in motors):
        raise ValueError("当前计算只适用于转速控制的电机模型")
    # 使用插件限速，不把动画用的 rotorVelocitySlowdownSim 再折算到物理转速。
    static = math.fsum(_number(m, "motorConstant") * _number(m, "maxRotVelocity")**2
                       for m in motors)
    return mass, static, motors


def quad_screen(model, limits, g):
    """无风、定高、忽略机身阻力及转动。以桨盘平移速度不超过 V 估计阻力界。"""
    mass, static, motors = _model_data(model, 4)
    v, acc = limits["max_horizontal"], limits["max_acceleration"]
    tilt = limits["tilt_limit_deg"]
    coeffs = [_number(m, "rotorDragCoefficient", positive=False) for m in motors]
    if min(coeffs) < 0:
        raise ValueError("旋翼阻力系数不可为负")
    drag = v * math.fsum(c * _number(m, "maxRotVelocity") for c, m in zip(coeffs, motors))
    # 任意水平加速度方向，含在限速处的横向加速度。阻力向量落在半径 drag 的球内。
    # 合力模长和倾角分别按最不利方向取界，两者不必出现在同一时刻。
    nominal = mass * math.hypot(g, acc)
    angle = (math.degrees(math.atan2(acc, g) + math.asin(drag / nominal))
             if drag < nominal else 180.0)
    return dict(mass_kg=mass, speed_m_s=v, acceleration_m_s2=acc, weight_n=mass*g,
                static_thrust_n=static, rotor_drag_bound_n=drag, thrust_bound_n=nominal+drag,
                tilt_bound_deg=angle, tilt_limit_deg=tilt,
                within_bounds=nominal+drag <= static and angle <= tilt)


def plane_screen(model, limits, g):
    """近地 CAS≈TAS，直线与协调平飞转弯的等效载荷。舵面中立，不求力矩配平。"""
    mass, static, _ = _model_data(model, 1)
    v = limits["max_airspeed"]
    faces = []
    for p in model.findall("plugin[@name='gz::sim::systems::LiftDrag']"):
        if _vector(p, "forward") != (1, 0, 0) or p.findtext("link_name") != "base_link":
            raise ValueError("此升阻估算仅适用于沿机头 +X 的机身气动面")
        up = _vector(p, "upward")
        if up == (0, 1, 0):
            continue  # 无侧滑，竖直尾翼不计入升力
        if up != (0, 0, 1):
            raise ValueError("此升阻估算不支持倾斜气动面")
        faces.append((_number(p, "area"), _number(p, "a0", False), _number(p, "cla"),
                      _number(p, "cda"), _number(p, "alpha_stall"), _number(p, "air_density")))
    if not faces or len({row[-1] for row in faces}) != 1:
        raise ValueError("需要相同空气密度下的水平 LiftDrag 气动面")
    q = 0.5 * faces[0][-1] * v**2
    cases = []
    for bank in (0.0, limits["roll_limit_deg"]):
        # 小角度近似下推力沿航迹。用总升力条件解机身迎角，舵偏贡献取零。
        lift = mass * g / math.cos(math.radians(bank))
        bias = sum(area * cla * a0 for area, a0, cla, *_ in faces)
        slope = sum(area * cla for area, _, cla, *_ in faces)
        alpha = (lift / q - bias) / slope
        # 只使用 LiftDrag 失速前斜率，超出区间时拒绝外推。
        valid = all(abs(alpha + a0) < stall for _, a0, _, _, stall, _ in faces)
        drag = (q * sum(area * cda * abs(alpha + a0) for area, a0, _, cda, *_ in faces)
                if valid else None)
        cases.append(dict(bank_deg=bank, lift_n=lift, linear_model_valid=valid,
                          alpha_deg=math.degrees(alpha) if valid else None,
                          drag_n=drag, static_minus_drag_n=static-drag if valid else None))
    return dict(mass_kg=mass, speed_m_s=v, static_thrust_n=static, dynamic_pressure_pa=q,
                max_drag_area_m2=static/q, cases=cases)


def audit():
    from fleet.flight_limits import load_limits
    cfg = load_limits()
    return {
        "scope": "Gazebo Harmonic 静态筛查。无风、定高、理想静推。未验证实际可达性或瞬态超速。",
        "quad_assumption": "只估算旋翼平移阻力上界，忽略机身阻力、角速度和分配损失。",
        "quad": quad_screen(vehicle_model("quad"), cfg["quad"], gravity("quad")),
        "plane_assumption": "近地 CAS≈TAS，舵面中立、无侧滑，忽略转动流场与推力垂向分量，未做力矩配平。",
        "plane": plane_screen(vehicle_model("plane"), cfg["plane"], gravity("plane")),
    }


def report(data):
    q, p = data["quad"], data["plane"]
    print(data["scope"])
    print(f"四旋翼 · 水平 {q['speed_m_s']:g} m/s，横向加速度 {q['acceleration_m_s2']:g} m/s²，"
          f"总质量 {q['mass_kg']:.3f} kg")
    print("  " + data["quad_assumption"])
    status = "简化界内" if q["within_bounds"] else "保守估算超界，需复核"
    print(f"  桨阻力界 {q['rotor_drag_bound_n']:.2f} N，需求界 / 静推 "
          f"{q['thrust_bound_n']:.2f} / {q['static_thrust_n']:.2f} N，倾角界 / 限值 "
          f"{q['tilt_bound_deg']:.2f}° / {q['tilt_limit_deg']:g}°。{status}。")
    print(f"固定翼 · 校准空速 {p['speed_m_s']:g} m/s，总质量 {p['mass_kg']:.3f} kg，"
          f"理想静推 {p['static_thrust_n']:.2f} N")
    print("  " + data["plane_assumption"])
    print(f"  动压约 {p['dynamic_pressure_pa']:.1f} Pa，等速时总等效阻力面积 CD·S 需 ≤ "
          f"{p['max_drag_area_m2']:.5f} m²。")
    for r in p["cases"]:
        label = f"  横滚 {r['bank_deg']:g}°，所需升力 {r['lift_n']:.2f} N"
        if r["linear_model_valid"]:
            print(f"{label}，估计阻力 {r['drag_n']:.2f} N，静推减阻力 "
                  f"{r['static_minus_drag_n']:+.2f} N。")
        else:
            print(f"{label}。超出失速前线性区，无法估计阻力。")
    print("负差值提示推力缺口风险。正差值仍需在 SITL 中检查定高、速度跟踪与控制饱和。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="输出含假设和单位的 JSON")
    args = parser.parse_args(argv)
    try:
        data = audit()
        if args.json:
            print(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2))
        else:
            report(data)
    except (OSError, ImportError, ValueError, KeyError, ET.ParseError) as exc:
        print(f"静态筛查失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
