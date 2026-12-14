#!/usr/bin/env python3
"""从共享三角网生成青岚越野与山洞预览，标准库即可运行。

python3 terrain/view.py
查看器可离线打开，右上角可将真实几何渲染为七视图。
"""
import argparse
import base64
import gzip
import json
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

CUT = 2.15


def section(faces, height):
    """闭合岩体与水平面相交后，逐带填充截面。只在查看器剖切模式显示。"""
    lines = []
    for _, points in faces:
        intersections = []
        for a, b in zip(points, points[1:] + points[:1]):
            if (a[2] <= height) == (b[2] <= height):
                continue
            t = (height - a[2]) / (b[2] - a[2])
            intersections.append(tuple(round(a[k] + (b[k] - a[k])*t, 6) for k in (0, 1)))
        if len(intersections) == 2:
            (x1, y1), (x2, y2) = sorted(intersections, key=lambda p: p[1])
            if y2 > y1:
                lines.append((y1, y2, x1, (x2-x1)/(y2-y1)))
    # 在任意两条相邻水平事件线的中点得到成对的入/出交点，保留内部洞穴。
    levels = sorted({y for line in lines for y in line[:2]})
    for lo, hi in zip(levels, levels[1:]):
        middle = .5 * (lo + hi)
        active = sorted((x+(middle-a)*s, x+(lo-a)*s, x+(hi-a)*s)
                        for a, b, x, s in lines if a < middle < b)
        if len(active) % 2:
            continue
        for (_, a, b), (_, c, d) in zip(active[::2], active[1::2]):
            if max(c-a, d-b) > .000001:
                yield '#38494b', [(a, lo, height), (c, lo, height), (d, hi, height), (b, hi, height)]


def encode(scenes):
    buf = bytearray()
    pack = struct.Struct('<fffBBBB').pack
    def append(faces):
        for color, verts in faces:
            rgb = bytes.fromhex(color[1:])
            points = [pack(x, y, z, *rgb, 255) for x, y, z in verts]
            for i in range(2, len(points)):
                buf.extend(points[0] + points[i-1] + points[i])
    for scene in scenes:
        append(scene.faces())
    triangles = len(buf)//48
    append(section(scenes[-1].terrain, CUT))
    count = len(buf)//48 - triangles
    code = base64.b64encode(gzip.compress(buf, compresslevel=4, mtime=0)).decode()
    return code, triangles, count


def generate(scenes, metadata, output):
    code, main_count, section_count = encode(scenes)
    payload = dict(cut=CUT, triangles=main_count, caps=section_count)
    for zone in ('course', 'cave'):
        payload[zone] = {key: metadata[zone].get(key, {}) for key in
                         ('views', 'routes', 'route_labels', 'spawn')}
    text = json.dumps(payload, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    template = Path(__file__).with_name('viewer.template').read_text(encoding='utf8')
    html = template.replace('__META__', text.replace('<', r'\u003c')).replace('__DATA__', code)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding='utf-8', newline='\n')
    print(f'{output.name}  {main_count:,} 个三角面，{section_count:,} 个剖面辅助三角形')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-o', '--output', default=ROOT/'docs/previews/Terrain_3D.html', type=Path)
    args = parser.parse_args()
    from terrain.create import scenes
    parts, info = scenes()
    generate(parts, info, args.output)


if __name__ == '__main__':
    main()
