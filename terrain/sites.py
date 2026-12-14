"""Gazebo 和 Isaac Sim 共用的试验段起点，单位 m 和 °。"""
import math,json
from pathlib import Path


def catalogue():
    data=json.loads(Path(__file__).with_name('sites.json').read_text(encoding='utf8'))
    return data,{k:(zone,points) for zone in ('course','cave') for k,points in data[zone]['routes'].items()}


def select(kind,world,site):
    data,table=catalogue()
    if site == 'cave_flight' and kind in ('sedan','offroad','humanoid','quadruped'):
        raise ValueError('空中参考线仅用于飞行器，地面模型可选 cave_spine')
    if kind=='plane':
        raise ValueError('固定翼应从机场跑道开始。地面试验段无法给出固定翼滑跑条件')
    if site not in table:
        raise ValueError('可选试验段 '+', '.join(table))
    source,points=table[site]
    scene=Path(world).stem if world else 'highlands'
    if scene not in (source,'highlands','qinglan'):
        raise ValueError(f'{scene} 不包含 {site}，请选择 highlands、qinglan 或 {source}')
    a,b=points[:2]
    angle=math.degrees(math.atan2(b[1]-a[1],b[0]-a[0]))
    # 洞内参考线的 z 表示采样高度，出生时模型必须落在平地，不预设飞行姿态。
    ox,oy,_=data['origin'] if scene=='qinglan' else (0,0,0)
    z = .24 if kind == 'quad' else .015
    if kind in ('humanoid','quadruped'):
        from fleet.assemble import DEFAULT_POSE
        z = DEFAULT_POSE[kind][2]
    return world or scene,[a[0]+ox,a[1]+oy,z,angle]


if __name__=='__main__':
    data,table=catalogue()
    for key,(zone,points) in table.items():
        print(f"{key:18} {data[zone]['route_labels'][key]:<12}  {select('car',zone,key)[1]}")
