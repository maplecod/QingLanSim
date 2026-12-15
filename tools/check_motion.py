#!/usr/bin/env python3
"""使用实际加载的 TOML 和控制器复算速度、圆弧与制动距离。无需 ROS 或仿真器。"""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(ROOT))
    sys.dont_write_bytecode = True

from fleet import motion
from fleet.flight_limits import FIELDS, level_turn, load_limits, parameters


def ground(kind, config=None):
    """50 Hz 跟随理想执行器反馈，依次测试超限加速、满速转向和常规减速。"""
    vehicle = motion.load(kind, config)
    cfg = vehicle.params
    ctrl = vehicle.control()
    r, track = vehicle.radius, vehicle.track
    vmax = cfg['max_linear']
    if cfg['max_wheel_speed']*r < vmax - 1e-7:
        raise ValueError(kind+' 轮速不足以支持配置的最大前进速度')
    v = w = longest = 0.
    dt = .02
    steps = math.ceil((vmax/cfg['max_acceleration'] + 2)/dt)
    stop = steps + 300
    n = stop + math.ceil((vmax/cfg['max_deceleration'] + 3)/dt)
    if n > 300000:
        raise ValueError('当前加减速设置超出离线验收时长')
    for i in range(n):
        t = i*dt
        ctrl.command(1.2*vmax if i < stop else 0., 5. if steps <= i < stop else 0., t)
        before = v
        if vehicle.wheelbase:
            target = ctrl.feedback(v,w,t,t)
            v = r*(target.wheel_rl+target.wheel_rr)/2
            w = r*(target.wheel_rr-target.wheel_rl)/track
        else:
            v,w = ctrl.sample(t,t)
        wheel = (abs(v)+track*abs(w)/2)/r
        longest = max(longest,wheel)
        if (not all(map(math.isfinite,(v,w))) or v < -1e-6 or v > vmax+1e-6 or
                wheel > cfg['max_wheel_speed']+1e-6 or
                abs(w) > cfg['max_angular']+1e-6 or
                abs(v*w) > cfg['max_lateral_acceleration']+1e-6 or
                not -cfg['max_deceleration']*dt-1e-6 <= v-before <= cfg['max_acceleration']*dt+1e-6):
            raise ValueError(f'{kind} 在 {t:.3f} s 发生越界 v={v:.6f}, w={w:.6f}')
        if i == steps-1 and not math.isclose(v,vmax,abs_tol=1e-6):
            raise ValueError(f'{kind} 直行速度不足 {v:.3f} / {vmax:g}')
        if i == stop-1:
            turn = dict(speed=v, yaw_rate=w, radius=abs(v/w) if w else None)
    if abs(v)>1e-6:
        raise ValueError(kind+' 正常制动未能停车')
    return dict(max_linear=vmax, max_reverse=cfg['max_reverse'], straight_rad_s=vmax/r,
                wheel_peak_rad_s=longest, wheel_cap_rad_s=cfg['max_wheel_speed'],
                ramp_time_s=vmax/cfg['max_acceleration'],
                accel_m=vmax**2/(2*cfg['max_acceleration']),
                brake_m=vmax**2/(2*cfg['max_deceleration']), steady_curve=turn)


def calculate():
    config = load_limits()
    data = {k: ground(k) for k in motion.WHEELED}
    for k in FIELDS:
        data[k] = dict(parameters=parameters(k,config),ideal_level_turn=level_turn(k,config))
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args()
    data = calculate()
    if args.json:
        print(json.dumps(data, indent=2, allow_nan=False))
        return
    print('离线运动学检查。车辆使用理想执行器反馈，飞机按无风定高近地条件估算。')
    for k in motion.WHEELED:
        a = data[k]
        radius = a['steady_curve']['radius']
        turn = f'{radius:.2f} m' if radius is not None else '仅直行'
        print(f"{k} 前进 {a['max_linear']:g} m/s，直行轮速 {a['straight_rad_s']:.2f} rad/s，"
              f"满速转弯半径 {turn}，匀加速段 {a['accel_m']:.1f} m，"
              f"正常制动段 {a['brake_m']:.1f} m。")
    for k in FIELDS:
        f = data[k]['ideal_level_turn']
        print(f"{k} {f['speed']:g} m/s，参考半径 {f['radius']:.2f} m，"
              f"航向角速度 {f['yaw_rate']:.4f} rad/s。")
    print('未计入感知延迟、打滑和风。不能据此认定物理仿真已达速。')


if __name__ == '__main__':
    main()
