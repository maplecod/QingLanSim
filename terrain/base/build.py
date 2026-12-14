#!/usr/bin/env python3
"""在隔离目录生成连续的青岚全图、分区、栅格、参考路线及离线预览。"""
import argparse
import base64
import csv
import gzip
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from terrain import export as io
from terrain import create
from terrain.base.layout import ZONES, network, district, starter
from terrain.geometry import Scene


def with_bounds(zone):
    """使用分区原点和实际宽高求全图 ENU 两角。左下角只是平面边界。"""
    x, y = zone["x"], zone["y"]
    dx, dy = zone["w"] / 2, zone["h"] / 2
    return {**zone, "lower_left": [x-dx, y-dy], "upper_right": [x+dx, y+dy]}


def add_connector(doc, preview):
    """接缝是 SDF 中的两个 box，直接读取它们，避免单独维护预览坐标。"""
    node = doc.find("world/model[@name='east_connector']")
    x, y, *_ = map(float, node.findtext("pose").split())
    seam = Scene("east_connector", x, y, 10, 14)
    for item in node.findall("link/visual"):
        pos = tuple(map(float, item.findtext("pose").split()))
        size = tuple(map(float, item.findtext("geometry/box/size").split()))
        rgba = tuple(map(float, item.findtext("material/diffuse").split()))
        color = "#" + bytes(round(v * 255) for v in rgba[:3]).hex()
        seam.box(*pos[:3], *size, color, yaw=pos[5], pitch=pos[4], roll=pos[3], solid=False)
    start = len(preview) // 16
    pack = struct.Struct("<fffBBBB").pack
    for color, face in seam.faces():
        vertices = [pack(a+x, b+y, c, *io.rgb(color), 255) for a,b,c in face]
        for i in range(2, len(face)):
            preview.extend(vertices[0]+vertices[i-1]+vertices[i])
    return dict(id=seam.name, x=x, y=y, w=seam.w, h=seam.h, peak=1, first=start,
                triangles=(len(preview)//16-start)//3)


def write_preview(output, meta, east, preview, doc):
    routes = {}
    with (output / "maps/routes/waypoints.csv").open(encoding="utf8") as stream:
        for row in csv.DictReader(stream):
            routes.setdefault(row["route_id"], []).append([float(row[t+"_m"]) for t in "xyz"])
    # 试验区原始路线按分区原点存放，与城市同屏时统一换算到全图 ENU。
    labels = []
    for zone in ("course", "cave"):
        for name, points in east[zone]["routes"].items():
            if name in routes:
                raise ValueError("参考线重名 " + name)
            routes[name] = [[a+b for a,b in zip(point, east["origin"], strict=True)]
                            for point in points]
            labels.append(east[zone]["route_labels"][name])
    objects = [*meta, add_connector(doc, preview)]
    if sum(s["triangles"] for s in objects)*48 != len(preview):
        raise ValueError("预览三角面与场景索引不一致")
    template = Path(__file__).with_name("preview.template").read_text(encoding="utf8")
    for key, value in (("__ROUTES__", routes), ("__ZONES__", objects), ("__EAST_LABELS__", labels)):
        encoded = json.dumps(value, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c")
        template = template.replace(key, encoded)
    data = base64.b64encode(gzip.compress(preview, compresslevel=3, mtime=0)).decode()
    target = output / "docs/previews/Qinglan_3D.html"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(template.replace("__DATA__", data), encoding="utf8")


def make(output):
    output = Path(output).resolve()
    worlds = output / "worlds"
    meshes = worlds / "meshes"
    # 只向新的暂存目录写地图，不可能用未扩建的底图覆盖已部署全图。
    if (worlds / "qinglan.sdf").exists():
        raise SystemExit("目标目录已有全图。请通过仓库根目录的 workspace.py build 在新目录重建。")
    meshes.mkdir(parents=True, exist_ok=True)
    routes_dir = output / "maps/routes"
    routes_dir.mkdir(parents=True, exist_ok=True)
    if not (worlds / "bench.sdf").is_file():
        shutil.copyfile(ROOT / "worlds/bench.sdf", worlds / "bench.sdf")
    doc, world = io.begin("qinglan")
    io.floor(world, 0, -300, 2400, 1200, 0)
    io.floor(world, -300, 600, 1800, 600, 1)
    meta, preview = [], bytearray()
    for i in range(len(ZONES)+1):
        scene = district(i) if i < len(ZONES) else network()
        start = len(preview)//16
        io.meshes(scene, preview, meshes)
        io.add_zone(world, scene, False)
        label = ZONES[i][1] if i < len(ZONES) else "环城路网"
        meta.append(dict(id=scene.name, label=label, x=scene.ox, y=scene.oy, w=scene.w, h=scene.h,
                         triangles=scene.nt, first=start, files=len(scene.files), peak=round(scene.peak,3),
                         colliders=len(scene.coll)+int(bool(scene.terrain))))
        if scene.name == "alpine":
            lines = "".join(f"{x+scene.ox:.3f},{y+scene.oy:.3f},{z:.4f}\n" for x,y,z in scene.passroad)
            (routes_dir / "mountain_profile.csv").write_text("x_m,y_m,z_surface_m\n"+lines, encoding="utf8")
        if scene.name != "network":
            root, local = io.begin(scene.name)
            if scene.name != "canal":
                io.floor(local, 0, 0, scene.w, scene.h, 0)
            io.add_zone(local, scene, True)
            io.output(root, scene.name, worlds)
    root, local = io.begin("starter")
    scene = starter()
    link = io.model(local, "calibration", 0, 0)
    for i,part in enumerate(scene.parts):
        io.geo(io.el(link, "visual", name=f"v_{i}"), part, True)
    for i,part in enumerate(scene.coll):
        io.geo(io.el(link, "collision", name=f"c_{i}"), part)
    io.output(root, "starter", worlds)

    start = len(preview)//16
    east = create.generate(output, base=doc, preview=preview)
    chunks = east["geometry"]
    meta.append(dict(id="highlands", label="越野区与回音峡", x=east["origin"][0], y=east["origin"][1],
                     w=east["size"][0], h=east["size"][1], first=start,
                     triangles=sum(z["triangles"] for z in chunks.values()),
                     files=sum(len(list(meshes.glob(key+"_*.dae"))) for key in chunks),
                     peak=max(z["height_m"] for z in chunks.values()),
                     colliders=sum(z["collisions"] for z in chunks.values())))
    meta = [with_bounds(zone) for zone in meta]
    (output / "maps/zones.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2)+"\n", encoding="utf8")
    for tool in ("check.py", "routes.py", "maps.py"):
        subprocess.run([sys.executable, "-B", str(ROOT/"tools"/tool), "--root", str(output)], check=True)
    write_preview(output, meta, east, preview, doc)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="独立的构建目录，不能包含已有全图")
    make(parser.parse_args().output)
