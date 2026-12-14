"""关节坐标、限位和具名目标。与消息系统和仿真平台无关。"""
from functools import lru_cache
import math
from .profiles import LEGS


def _vector(element, path, count):
    values = tuple(map(float, element.findtext(path, " ".join(["0"] * count)).split()))
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError("无效关节参数 " + path)
    return values


@lru_cache(maxsize=2)
def _joints(kind):
    if kind not in LEGS:
        raise ValueError("机型不支持关节控制 " + str(kind))
    from .legged import build
    model = build(kind)
    links = {link.get("name"): _vector(link, "pose", 6) for link in model.findall("link")}
    table = []
    for joint in model.findall("joint"):
        parent, child = joint.findtext("parent"), joint.findtext("child")
        if (joint.get("type") != "revolute" or any(links[parent][3:]) or any(links[child][3:])
                or any(_vector(joint, "pose", 6))):
            raise ValueError("关节必须以子体零姿态原点为转轴 " + joint.get("name"))
        xyz = tuple(links[child][i] - links[parent][i] for i in range(3))
        axis = _vector(joint, "axis/xyz", 3)
        if not math.isclose(math.hypot(*axis), 1., abs_tol=1.e-7):
            raise ValueError("关节轴未归一化 " + joint.get("name"))
        limit = {k: float(joint.findtext("axis/limit/" + k)) for k in
                 ("lower", "upper", "velocity", "effort")}
        if not (all(map(math.isfinite, limit.values())) and limit["lower"] <= 0 <= limit["upper"]
                and limit["velocity"] > 0 and limit["effort"] > 0):
            raise ValueError("关节零位或力矩、速度限制异常 " + joint.get("name"))
        table.append(dict(name=joint.get("name"), parent=parent, child=child,
                          xyz=xyz, axis=axis, **limit))
    return table


def joint_table(kind):
    return [dict(row) for row in _joints(kind)]


def update_targets(table, current, names, positions):
    """只接受非空、无重名且全部有效的目标。未给出的关节保持旧目标。"""
    names, positions = tuple(names), tuple(positions)
    if not names or len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError("关节名和位置需一一对应且不可重名")
    lookup = {j["name"]: j for j in table}
    result = dict(current)
    for name, value in zip(names, positions):
        j = lookup.get(name)
        if j is None:
            raise ValueError("未知关节 " + str(name))
        value = float(value)
        if not math.isfinite(value) or not j["lower"] <= value <= j["upper"]:
            raise ValueError(f"{name} 超出关节限位 [{j['lower']}, {j['upper']}] rad")
        result[name] = value
    return result


def axis_rotation(axis, angle):
    """从局部关节单位轴和弧度得到 TF 用的 xyzw 四元数。"""
    if not math.isfinite(angle):
        raise ValueError("无效关节角度")
    s = math.sin(angle / 2.)
    return (*(a*s for a in axis), math.cos(angle / 2.))
