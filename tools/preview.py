#!/usr/bin/env python3
"""从八款模型的本地 SDF 生成离线装配浏览器。

python3 tools/preview.py
python3 tools/preview.py --models models -o docs/previews/Fleet_3D.html
网页顶部可将八款模型的尺寸、质量和渲染效果导出为 Fleet_Eight.jpg。
"""
from argparse import ArgumentParser
from pathlib import Path
from math import cos, sin, sqrt, isfinite, degrees
from xml.etree import ElementTree as ET
import json
import sys

ROOT = Path(__file__).resolve().parents[1]
FILES = ('ql_car', 'ql_quad', 'ql_plane', 'qinglan_rover',
         'ql_sedan', 'ql_offroad', 'ql_humanoid', 'ql_quadruped')


def numbers(text, length=None):
    values = [float(v) for v in text.split()]
    if not all(map(isfinite, values)) or (length and len(values) != length):
        raise ValueError('无效 SDF 数值 ' + text)
    return values


def pose(element):
    p = element.find('pose')
    if p is None:
        return [0.] * 6
    if p.get('relative_to') or p.get('degrees') in ['true', '1']:
        raise ValueError('预览工具使用相对父级的米制位姿和弧度')
    return numbers(p.text, 6)


def matrix(p):
    x, y, z, roll, pitch, yaw = p
    c, s, t, v, j, k = cos(yaw), sin(yaw), cos(pitch), sin(pitch), cos(roll), sin(roll)
    return ((c*t, c*v*k-s*j, c*v*j+s*k, x),
            (s*t, s*v*k+c*j, s*v*j-c*k, y),
            (-v, t*k, t*j, z), (0, 0, 0, 1))


def compose(a, b):
    return [[round(sum(i*j for i, j in zip(x, y)), 10) for y in zip(*b)] for x in a[:3]]


def geometry(name, index, parent, element):
    shape = element.find('geometry')[0]
    if shape.tag == 'box':
        size = numbers(shape.findtext('size'), 3)
    elif shape.tag == 'cylinder':
        size = [float(shape.findtext('radius')), float(shape.findtext('length'))]
    elif shape.tag == 'sphere':
        size = [float(shape.findtext('radius'))]
    else:
        raise ValueError('外观预览暂不支持 ' + shape.tag)
    if not all(isfinite(v) and v > 0 for v in size):
        raise ValueError(name + ' 出现异常尺寸')
    color = numbers(element.findtext('material/diffuse', '0.48 0.56 0.61 1'))
    return index, shape.tag, compose(parent, matrix(pose(element))), size, color[:3]


def bounds(part):
    _, kind, mat, size, _ = part
    for row in mat:
        if kind == 'box':
            radius = sum(abs(a)*d/2 for a, d in zip(row, size))
        elif kind == 'sphere':
            radius = size[0]
        else:
            radius = size[0]*sqrt(row[0]**2+row[1]**2)+.5*size[1]*abs(row[2])
        yield row[3] - radius, row[3] + radius


def joint_axis(joint, child):
    """把关节锚点和转轴换算到零位模型坐标，供预览器沿父子链累乘。"""
    frame = compose(child, matrix(pose(joint)))
    xyz = joint.find('axis/xyz')
    axis = numbers(xyz.text, 3)
    expressed = xyz.get('expressed_in', '')
    if expressed not in ('', '__model__'):
        raise ValueError('转轴应使用关节或模型坐标系')
    if not expressed:
        axis = [sum(a*b for a, b in zip(r, axis)) for r in frame]
    length = sqrt(sum(x*x for x in axis))
    if length < 1e-9:
        raise ValueError('转轴不能为零')
    limits = [round(degrees(float(joint.findtext('axis/limit/'+k))), 4)
              for k in ('lower', 'upper')]
    if not all(map(isfinite, limits)) or limits[0] > limits[1]:
        raise ValueError('无效关节限位 ' + joint.get('name', ''))
    return dict(pivot=[r[3] for r in frame], axis=[x/length for x in axis], limits=limits)


# 保留原有工具的导入入口。
gimbal_axis = joint_axis


def parse(path):
    root = ET.parse(path).getroot()
    m = root if root.tag == 'model' else root.find('model')
    if m is None:
        raise ValueError('需要独立模型的 SDF 文件')
    links, parts, hulls, sensors = [], [], [], []
    plate, markers = None, {}
    joints = {j.findtext('child'): j for j in m.findall('joint')}
    for i, link in enumerate(m.findall('link')):
        name = link.get('name')
        parent = matrix(pose(link))
        joint = joints.get(name)
        info = dict(id=name, center=pose(link)[:3], mass=float(link.findtext('inertial/mass', '0')))
        if joint is not None:
            info.update(joint=joint.get('name'), parent=joint.findtext('parent'), kind=joint.get('type'))
            if info['kind'] == 'revolute':
                info.update(joint_axis(joint, parent))
                for key in ('yaw', 'pitch'):
                    if 'gimbal_'+key in info['joint'] or 'gimbal_'+key in name:
                        info.update(drive=key)
        links.append(info)
        for tag, dest in [('visual', parts), ('collision', hulls)]:
            for element in link.findall(tag):
                part = geometry(name, i, parent, element)
                dest.append(part)
                key = element.get('name', '')
                if key == 'c_pad_plate':
                    (x0, x1), (y0, y1), (_, top) = bounds(part)
                    plate = dict(center=[(x0+x1)/2, (y0+y1)/2, top], mm=round(1000*(x1-x0)))
                elif key.startswith('v_pad_aruco_'):
                    markers.setdefault(int(key.split('_')[3]), []).append(part)
        for sensor in link.findall('sensor'):
            kind = sensor.get('type')
            if '/mmwave/' in sensor.findtext('topic','') or sensor.get('name','').startswith('radar_'):
                kind = 'mmwave'
            frame = compose(parent, matrix(pose(sensor)))
            item = dict(id=sensor.get('name'), kind=kind, link=i,
                        center=[r[3] for r in frame], direction=[r[0] for r in frame],
                        left=[r[1] for r in frame],
                        rate=float(sensor.findtext('update_rate', '0')))
            if sensor.find('camera/image') is not None:
                item.update(image=[int(sensor.findtext('camera/image/'+k))
                                   for k in ('width', 'height')])
                if sensor.find('camera/horizontal_fov') is not None:
                    half = .5 * float(sensor.findtext('camera/horizontal_fov'))
                    item['sector'] = [-half, half]
            if sensor.find('lidar/range') is not None:
                item.update(distance=[float(sensor.findtext('lidar/range/'+k))
                                      for k in ('min', 'max')])
            if sensor.find('lidar/scan/horizontal') is not None:
                horizontal = sensor.find('lidar/scan/horizontal')
                item['sector'] = [float(horizontal.findtext(key)) for key in ('min_angle', 'max_angle')]
                item['samples'] = int(horizontal.findtext('samples'))
            sensors.append(item)
    if not parts:
        raise ValueError('未找到可见几何')
    indexed = {link['id']: i for i, link in enumerate(links)}
    for link in links:
        link['base'] = indexed[link['parent']] if 'parent' in link else -1
    for i in indexed.values():
        visited = set()
        while i != -1:
            if i in visited:
                raise ValueError('SDF 关节树存在环路')
            visited.add(i)
            i = links[i]['base']
    edges = list(zip(*(list(bounds(p)) for p in parts)))
    lo = [min(v[0] for v in edge) for edge in edges]
    hi = [max(v[1] for v in edge) for edge in edges]
    drive = m.find("plugin[@name='gz::sim::systems::DiffDrive']")
    axle = {k: float(drive.findtext(k)) for k in ('wheel_separation', 'wheel_radius')} if drive is not None else None
    # 俯视相机固定对准真实碰撞板中心。放大时不重新居中，以便观察标记偏移。
    if plate:
        plate['markers'] = []
        for marker, bars in markers.items():
            xs = [next(bounds(bar)) for bar in bars]
            width = max(x[1] for x in xs)-min(x[0] for x in xs)
            plate['markers'].append(dict(id=marker, mm=round(width*1000)))
        plate['markers'].sort(key=lambda item: -item['mm'])
    return dict(id=m.get('name'), links=links, plate=plate, parts=parts, hulls=hulls, sensors=sensors, axle=axle,
                mass=sum(x['mass'] for x in links), lo=lo, hi=hi,
                dims=[round(b-a, 6) for a, b in zip(lo, hi)])


def main():
    # 从任意工作目录直接运行时也使用本工程的预设姿态。
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from fleet.legged import presets
    arg = ArgumentParser(description=__doc__)
    arg.add_argument('--models', type=Path, default=ROOT / 'models')
    arg.add_argument('-o', '--output', type=Path, default=ROOT / 'docs/previews/Fleet_3D.html')
    args = arg.parse_args()
    data = [parse(args.models / name / 'model.sdf') for name in FILES]
    for item in data:
        if item['id'] in ('ql_humanoid', 'ql_quadruped'):
            item['presets'] = {k: {j: degrees(angle) for j, angle in p.items()}
                               for k, p in presets(item['id'][3:]).items()}
    content = json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    template = (Path(__file__).with_name('viewer.template')).read_text(encoding='utf-8')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(template.replace('__FLEET__', content.replace('<', r'\u003c')), encoding='utf-8')
    for item in data:
        print(item['id'], '可见几何',len(item['parts']),'碰撞体',len(item['hulls']),
              '质量',round(item['mass'],4),'外形尺寸',item['dims'])


if __name__ == '__main__':
    main()
