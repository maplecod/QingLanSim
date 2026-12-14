#!/usr/bin/env python3
"""从主世界的碰撞几何核验固定任务，生成以世界坐标表示的航点和报告。
运行 python3 tools/routes.py。只使用 Python 标准库，不启动 Gazebo。
"""
import argparse
import csv
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDF = ROOT / "worlds" / "qinglan.sdf"
STEP = 0.05  # 线段采样间距上限，米
RADII = {"rover": 0.30, "uav": 0.50}


def routes():
    # 所有输出都使用世界坐标，Z 是检查球心的高度。
    def rover(key, label, ox, oy, xy):
        return key, label, "rover", [(ox+x, oy+y, 0.35) for x, y in xy]

    for i, cm in enumerate([70, 80, 90, 120, 160, 240]):
        y = 45 + 11*i
        yield rover("gate_%03d" % cm, "净宽 %.2f m 门" % (cm/100),
                    -300, 0, [(20, y), (60, y), (103, y)])
    for key, label, y in [("south", "南", 185), ("north", "北", 215)]:
        yield rover("bypass_"+key, "绕行"+label+"通道", -300, 0,
                    [(25, 200), (74, 200), (74, y), (183, y), (183, 200), (253, 200)])
    yield rover("freight", "集装箱通道", 900, -600, [(40, -163), (247, -163)])
    yield rover("warehouse", "货架仓库", 300, -600, [(-121, 88), (-121, 242)])
    yield rover("runway", "机场跑道中线", -600, -600, [(-490, 0), (490, 0)])
    yield rover("main_loop", "跨区道路闭环", 0, 0,
                [(0, 0), (-900, 0), (-900, 300), (900, 300), (900, 0), (0, 0)])
    yield "air_gates", "多高度矩形门", "uav", [
        (x-900, 72, z) for x, z in [(24, 10), (60, 10), (99, 12), (138, 15),
                                    (177, 13), (216, 10), (258, 10)]]
    yield "air_rings", "四道多边形环", "uav", [
        (x-900, 148, z) for x, z in [(24, 22), (55, 22), (108, 27),
                                     (161, 32), (214, 36), (258, 36)]]
    yield "canal", "运河桥下穿行", "uav", [(900, 500, 4), (900, 690, 4)]


def numbers(s, n):
    v = tuple(float(x) for x in s.split())
    if len(v) != n or not all(map(math.isfinite, v)):
        raise ValueError("无效数值 " + s)
    return v


def pose(e):
    p = e.find("pose")
    if p is None:
        return (0.,)*6
    if p.get("relative_to") or p.get("degrees") in ("1", "true"):
        raise ValueError("只支持相对父级的弧度位姿")
    return numbers(p.text, 6)


def axes(roll, pitch, yaw):
    # SDF 欧拉角按 Rz * Ry * Rx 组成。转置后各行对应本地坐标轴。
    a, b = math.cos(yaw), math.sin(yaw)
    c, d = math.cos(pitch), math.sin(pitch)
    e, f = math.cos(roll), math.sin(roll)
    return ((a*c, b*c, -d), (a*d*f-b*e, b*d*f+a*e, c*f),
            (a*d*e+b*f, b*d*e-a*f, c*e))


@dataclass
class Solid:
    name: str
    kind: str
    center: tuple
    axis: tuple
    half: tuple
    bounds: tuple
    floor: bool

    def distance(self, x, y, z):
        """点到闭实体的欧氏距离，内部返回零。"""
        x, y, z = x-self.center[0], y-self.center[1], z-self.center[2]
        a, b, c = self.half
        if self.kind == "sphere":
            return max(0., math.sqrt(x*x+y*y+z*z)-a)
        u, v, w = self.axis
        i = x*u[0]+y*u[1]+z*u[2]
        j = x*v[0]+y*v[1]+z*v[2]
        k = x*w[0]+y*w[1]+z*w[2]
        dz = max(abs(k)-c, 0.)
        if self.kind == "cylinder":
            dr = max(math.hypot(i, j)-a, 0.)
            return math.hypot(dr, dz)
        dx = max(abs(i)-a, 0.)
        dy = max(abs(j)-b, 0.)
        return math.sqrt(dx*dx + dy*dy + dz*dz)


def geometry(source=SDF):
    world = ET.parse(source).getroot().find("world")
    if world is None or world.find(".//include") is not None:
        raise ValueError("需使用全部碰撞体内联的主世界")
    items, skipped = [], []
    for model in world.findall("model"):
        mp = pose(model)
        if any(mp[3:]) or model.find("model") is not None:
            raise ValueError("当前校验器只支持整体平移的单层模型")
        for link in model.findall("link"):
            if any(pose(link)):
                raise ValueError("当前校验器要求 link 位姿为单位变换")
            for col in link.findall("collision"):
                name = "/".join(e.get("name", "?") for e in (model, link, col))
                cp = pose(col)
                center = tuple(mp[k]+cp[k] for k in range(3))
                axis = axes(*cp[3:])
                g = col.find("geometry")[0]
                if g.tag == "mesh":
                    uri = g.findtext("uri", "").strip()
                    if uri not in {"meshes/alpine_surface.stl", "meshes/cave_surface.stl"} or uri in skipped:
                        raise ValueError("不能自动跳过额外网格 " + name)
                    skipped.append(uri)
                    continue
                if g.tag == "box":
                    half = tuple(v/2 for v in numbers(g.findtext("size"), 3))
                elif g.tag == "sphere":
                    half = (float(g.findtext("radius")),)*3
                elif g.tag == "cylinder":
                    r = float(g.findtext("radius"))
                    half = (r, r, float(g.findtext("length"))/2)
                else:
                    raise ValueError("不支持的碰撞几何 " + g.tag)
                if not all(v > 0 and math.isfinite(v) for v in half):
                    raise ValueError("碰撞体尺寸非法 " + name)
                extent = tuple(sum(abs(axis[i][j])*half[i] for i in range(3)) for j in range(3))
                bounds = tuple((p-d, p+d) for p, d in zip(center, extent))
                floor = bounds[2][1] <= 1e-7
                items.append(Solid(name, g.tag, center, axis, half, bounds, floor))
    if not items or not any(c.floor for c in items):
        raise ValueError("主世界中没有找到基本碰撞体或地基")
    if len(items)+len(skipped) != len(world.findall(".//collision")):
        raise ValueError("有未读取的碰撞体")
    return items, skipped


def interval(c, a, delta, n, bound):
    # 只在当前最小距离扩展过的包围盒内加密计算，区间边缘向外取整。
    lo, hi = 0, n
    if math.isinf(bound):
        return lo, hi
    for x, d, (u, v) in zip(a, delta, c.bounds):
        if not d:
            if x < u-bound or x > v+bound:
                return 1, 0
            continue
        p = (u-bound-x)*n/d
        q = (v+bound-x)*n/d
        lo = max(lo, math.floor(min(p, q)))
        hi = min(hi, math.ceil(max(p, q)))
    return lo, hi


def check(items, pts, radius):
    # 同时记录全体和高于地面碰撞体，避免平地的 5 cm 恒定间距掩盖侧向变化。
    best = [math.inf, math.inf]
    length, spacing, count = 0., 0., 1
    for a, b in zip(pts, pts[1:]):
        delta = tuple(y-x for x, y in zip(a, b))
        d = math.sqrt(sum(x*x for x in delta))
        n = max(1, math.ceil(d/STEP))
        spacing = max(spacing, d/n)
        length += d
        count += n
        mins = tuple(map(min, a, b))
        maxs = tuple(map(max, a, b))
        candidates = []
        for c in items:
            j = int(not c.floor)
            lb = math.sqrt(sum(max(0., u-hi, lo-v)**2
                               for (u, v), lo, hi in zip(c.bounds, mins, maxs)))
            if lb < best[j]:
                candidates.append((lb, j, c))
        candidates.sort(key=lambda arg: arg[0])
        for lb, j, c in candidates:
            if lb >= best[j]:
                continue
            first, last = interval(c, a, delta, n, best[j])
            ax, ay, az = a
            dx, dy, dz = delta
            val = best[j]
            for i in range(first, last+1):
                t = i/n
                val = min(val, c.distance(ax+t*dx, ay+t*dy, az+t*dz))
            best[j] = val
    sample = min(best)-radius
    # 点到闭集的距离是 1-Lipschitz 函数，最远处距最近采样点不超过半个间距。
    lower = sample-spacing/2
    state = "通过" if lower > 1e-8 else "接触或相交" if sample <= 1e-8 else "需加密复核"
    return length, count, sample, lower, best[1]-radius, state


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT, help="完整地图及航点的工作目录")
    root = parser.parse_args().root.resolve()
    source = root / "worlds" / "qinglan.sdf"
    out_dir = root / "maps/routes"
    if not source.is_file():
        raise SystemExit("缺少 worlds/qinglan.sdf，请先生成完整场景。")
    items, skipped = geometry(source)
    jobs = list(routes())
    results = [(key, label, kind, check(items, pts, RADII[kind]))
               for key, label, kind, pts in jobs]
    out_dir.mkdir(parents=True, exist_ok=True)
    with (out_dir/"waypoints.csv").open("w", encoding="utf-8", newline="") as out:
        f = csv.writer(out, lineterminator="\n")
        f.writerow(["route_id", "vehicle", "index", "x_m", "y_m", "z_m", "radius_m"])
        for key, label, kind, pts in jobs:
            for i, p in enumerate(pts):
                f.writerow([key, kind, i, *("%.3f" % x for x in p), "%.2f" % RADII[kind]])
    passed = sum(r[-1][-1] == "通过" for r in results)
    total = sum(r[-1][1] for r in results)
    lines = [
        "# 青岚世界 · 参考路线几何核验", "",
        f"以完整场景 `worlds/qinglan.sdf` 为准。共检查 {len(items):,} 个基本碰撞体，"
        f"{total:,} 个路线采样点，{passed}/{len(jobs)} 条路线通过几何净距检查。", "",
        "## 航点和检查口径", "",
        "- [waypoints.csv](waypoints.csv) 使用世界坐标，单位为米，X 向东、Y 向北、Z 向上。"
        "按 route_id 选取任务，按 index 从 0 开始连接相邻航点。分区独立场景如已平移至原点，需先扣除对应分区偏移。",
        "- rover 以半径 0.30 m 的球代表车体，球心固定在 z = 0.35 m。uav 以半径 0.50 m 的球代表飞行器。"
        "航点 Z 表示核验球心高度，使用时需根据具体模型的原点和外形换算。",
        "- 在各段按不超过 0.05 m 的间距等分并包含端点。先用世界包围盒剔除不可能更近的物体，再将球心变换至每个碰撞体的局部坐标，"
        "按实体盒、有限圆柱和球的距离计算净距。零或负值表示接触或重叠。",
        "- 全体最小净距包含地面，地上物一列仅统计最高点高于 z = 0 的实体。按各路线的最大采样间距的一半扣减全体最小值，"
        "得到整条折线的保守下界。下界严格为正才计作通过，判断使用未舍入数据。",
        "- 校验仅针对所列静态碰撞几何。未检查外观装饰、动力学、转弯半径、跟踪误差、速度、起降过程或车轮接地，"
        "也未在 Gazebo 中实跑。飞行路线从首个空中点开始。",
    ]
    if skipped:
        lines.append("- 山地与洞穴三角网格 " + "、".join("`"+u+"`" for u in skipped)
                     + " 未计入距离。此处 15 条路线避开山体与洞穴区域。该表不验证东区参考线或山路的通行性。")
    lines += ["", "## 逐条结果", "",
              "长度和净距均为米。最小值指采样点的球表面净距，保守下界针对全体已检查碰撞体。", "",
              "| 路线 ID | 场景 | 长度 | 采样点数 | 全体最小值 | 保守下界 | 地上物最小值 | 结果 |",
              "|---|---|---:|---:|---:|---:|---:|---|"]
    for key, label, _, (d, n, gap, lower, above, state) in results:
        lines.append(f"| `{key}` | {label} | {d:.2f} | {n:,} | {gap:.4f} | {lower:.4f} | {above:.4f} | {state} |")
    lines += ["", "在工程根目录执行 `python3 tools/routes.py` 可重算并覆盖本报告和航点表。", ""]
    (out_dir/"verification.md").write_text("\n".join(lines), encoding="utf-8")
    print(f"Route checks: {passed}/{len(jobs)} passed, {total} samples, {len(items)} primitives.")
    if passed != len(jobs):
        raise SystemExit("有路线未通过，请查看 maps/routes/verification.md。")


if __name__ == "__main__":
    main()

