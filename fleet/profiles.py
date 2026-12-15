"""新增地面平台的几何、配置和控制类型。配置按机型解析，禁止混用。"""
from pathlib import Path
from . import sensors
from .road import SPECS

ROAD = tuple(SPECS)
ACKERMANN = ("car", *ROAD)
LEGS = ("humanoid", "quadruped")
NEW = ROAD + LEGS
CONFIG = Path(__file__).resolve().parents[1] / "config"


def motion(kind, config=None):
    """供遥控器、规划器及离线检查读取与启动器同源的阿克曼参数。"""
    if kind == "car":
        return sensors.load_config(Path(config or CONFIG / "car.toml").expanduser())["vehicle"]
    if kind in ROAD:
        return load(kind, config)["vehicle"]
    raise ValueError("未注册的阿克曼底盘 " + str(kind))


def load(kind, config=None):
    if kind not in NEW:
        raise ValueError("无效平台 " + str(kind))
    file = Path(config or CONFIG / (kind + ".toml")).expanduser()
    with file.open("rb") as stream:
        raw = sensors.tomllib.load(stream)
    declared = raw.pop("platform", kind)
    if declared != kind:
        raise ValueError(f"配置属于 {declared}，当前平台为 {kind}")
    if kind in LEGS and raw.get("vehicle"):
        raise ValueError("腿式平台仅支持关节目标，不能配置车速控制器")
    cfg = sensors.validate(raw, namespace=kind)
    if kind in LEGS:
        from .articulation import joint_table
        cfg["vehicle"] = {}
        reserved = {j["child"] for j in joint_table(kind)}
        for sensor in cfg["sensors"]:
            if {sensor["frame"], sensor.get("optical")} & reserved:
                raise ValueError("传感器与本体 TF 重名 " + sensor["name"])
    cfg["vehicle"].update(name="ql_" + kind, kind=kind)
    return cfg
