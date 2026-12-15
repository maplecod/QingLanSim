"""青岚 SITL 的速度上限与无风水平机动估算。仅在本地仿真进程启动时设置参数。"""
import json
import math
from pathlib import Path
import re
try:
    import tomllib
except ImportError:
    import tomli as tomllib

CONFIG = Path(__file__).resolve().parents[1] / 'config/flight.toml'
G = 9.80665
# 配置字段、对应 PX4 参数、本项目允许的仿真范围。
FIELDS = {
    'quad': {
        'max_horizontal': ('MPC_XY_VEL_MAX', 1., 20.),
        'max_acceleration': ('MPC_ACC_HOR_MAX', 2., 15.),
        'tilt_limit_deg': ('MPC_TILTMAX_AIR', 20., 60.),
    },
    'plane': {
        'max_airspeed': ('FW_AIRSPD_MAX', 1., 60.),
        'roll_limit_deg': ('FW_R_LIM', 35., 65.),
    }
}


def load_limits(path=CONFIG):
    with Path(path).open('rb') as stream:
        data = tomllib.load(stream)
    if set(data) != set(FIELDS):
        expected = '、'.join(f'[{kind}]' for kind in FIELDS)
        raise ValueError('flight.toml 需要且仅允许 ' + expected)
    for kind, fields in FIELDS.items():
        values = data[kind]
        if not isinstance(values, dict) or set(values) != set(fields):
            raise ValueError(f'请核对 flight.toml 的 [{kind}] 字段')
        for key, (_, lo, hi) in fields.items():
            n = values[key]
            if type(n) not in (float, int) or not math.isfinite(n) or not lo <= n <= hi:
                raise ValueError(f'{kind}.{key} 需要在 {lo} 至 {hi} 之间')
    quad = data['quad']
    if quad['max_acceleration'] > G * math.tan(math.radians(quad['tilt_limit_deg'])):
        raise ValueError('水平加速度超过该倾角可提供的理论上限')
    return data


def parameters(kind, config):
    values = config[kind]
    params = {}
    if kind == 'quad':
        # 独立限速。禁止总速度旋钮重写水平上限，不提升手动与任务巡航速度。
        params['MPC_XY_VEL_ALL'] = -10.
        params['SYS_VEHICLE_RESP'] = -.4
    for key, (param, _, _) in FIELDS[kind].items():
        params[param] = values[key]
    return params


def level_turn(kind, config):
    """无风、无爬升、匀速圆弧。固定翼按近地 CAS≈TAS 估算。"""
    p = config[kind]
    if kind == 'quad':
        v, lateral = p['max_horizontal'], p['max_acceleration']
    elif kind == 'plane':
        v = p['max_airspeed']
        lateral = G * math.tan(math.radians(p['roll_limit_deg']))
    else:
        raise ValueError(f'{kind} 尚未配置定高机动模型')
    return dict(speed=v, lateral=lateral, radius=v*v/lateral, yaw_rate=lateral/v)


def write_limits(folder, kind):
    """离线导出与实启使用同一份配置，便于检查不同仿真入口。"""
    config = load_limits()
    data = dict(kind=kind, scope="SITL", parameters=parameters(kind, config),
                ideal_level_turn=level_turn(kind, config))
    (Path(folder) / 'flight_limits.json').write_text(
        json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf8')
    return data


def startup_text(original, kind, config):
    """在机型默认值之后、控制器启动之前写入参数。找不到明确位置就拒绝猜测。"""
    anchor = re.compile(r'(?m)^[ \t]*\.[ \t]+[^\n#]*?/rc\.vehicle_setup[ \t]*(?:#[^\n]*)?$')
    matches = list(anchor.finditer(original))
    if len(matches) != 1:
        raise ValueError('PX4 SITL rcS 中未找到唯一的 rc.vehicle_setup 调用，无法确认限速生效')
    params = parameters(kind, config)
    lines = ['# Qinglan: local PX4 SITL only']
    # 已有巡航/最低速度必须与上限兼容，发现冲突时拒绝静默修改它们。
    if kind == 'plane':
        constraints = ['FW_AIRSPD_MIN', 'FW_AIRSPD_TRIM', 'FW_AIRSPD_STALL']
        cap = params['FW_AIRSPD_MAX']
    elif kind == 'quad':
        constraints = ['MPC_XY_CRUISE', 'MPC_VEL_MANUAL']
        cap = params['MPC_XY_VEL_MAX']
    else:
        raise ValueError(f'{kind} 尚未配置 PX4 速度检查')
    for name in constraints:
        lines.append(f'if param greater {name} {cap:.9g}; then echo "Qinglan: {name} > {cap:.9g}" >&2; exit 1; fi')
    for key, value in params.items():
        lines.append(f'param set {key} {value:.9g} fail || exit 1')
    lines.append(matches[0].group())
    for key, value in params.items():
        lines.append(f'param compare {key} {value:.9g} || {{ echo "Qinglan: {key} mismatch" >&2; exit 1; }}')
    lines.append('echo "Qinglan SITL checked: ' + ' '.join(f'{k}={v:.9g}' for k,v in params.items()) + '"')
    return original[:matches[0].start()] + '\n'.join(lines) + original[matches[0].end():]


def sitl_command(binary, kind, folder, *, classic=False):
    """原始 PX4 ROMFS 只读，启动脚本与参数存储使用本次仿真独立工作目录。"""
    binary = Path(binary).absolute()
    build = binary.parent.parent
    if binary.name != 'px4' or build.name != 'px4_sitl_default' or binary.parent.name != 'bin':
        raise ValueError('仅支持本地 build/px4_sitl_default/bin/px4 仿真进程')
    config = load_limits()
    etc = build/'etc'
    startup = startup_text((etc/'init.d-posix/rcS').read_text(encoding='utf8'), kind, config)
    work = Path(folder).resolve() / ('sitl_' + kind)
    work.mkdir(parents=True, exist_ok=True)
    script = work/'rc.ql'
    script.write_bytes(startup.encode('utf-8'))
    args = [str(binary), str(etc), '-s', 'rc.ql', '-i', '0']
    if classic:
        args.append('-d')
    return args, work
