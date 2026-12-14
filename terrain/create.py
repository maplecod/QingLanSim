"""青岚东部扩建区。共享一份定义生成 Gazebo 地图、USD 引用和本地预览。"""
from pathlib import Path
import json
from xml.etree import ElementTree as ET
from .geometry import Scene
from . import export as io

ROOT = Path(__file__).resolve().parents[1]
OFFSET = 1500
ZONE_IDS = ('ridge_road','course','cave')


def scenes():
    from . import course, cave
    road,test,rock=[Scene(k,0,0,600,600) for k in ZONE_IDS]
    # 600 米见方的独立分区，在完整地图中仅向东平移 1500 米。
    road.flat(0,0,600,600,'#939977',.0001)
    road.flat(0,0,600,19.95,'#a9aa98',.003)
    road.flat(0,0,600,13.60,'#4d5962',.008)
    road.flat(0,0,600,.145,'#edba57',.010)
    for side in (-1,1):
        for x in range(-288,292,12):
            road.flat(x,side*6.28,6,.14,'#ededdd',.013)
        for x in (-286,-244,-150,-100,100,158,239,283):
            road.cyl(x,side*8.4,.44,.105,.88,'#f1e9d6',n=9)
            road.cyl(x,side*8.4,.68,.109,.16,'#eb792d',solid=False,n=9)
    # 稀疏边界植被，留出北侧山洞及南侧桥梁所有接入口。
    for sign in (-1,1):
        for y in range(-274,279,17):
            if abs(y)<17 or 125<y<178: continue
            road.tree(sign*road.rng.uniform(282,292),y,road.rng.uniform(4,10),1)
    road.flat(0,10,10,6,'#636d70',.013)
    road.flat(0,-10,10,6,'#636d70',.013)
    data={'origin':[OFFSET,0,0], 'size':[600,600], 'course':course.build(test),'cave':cave.build(rock)}
    return [road,test,rock],data


def generate(output=ROOT, *, base=None, preview=None):
    """将东区并入内存中的城市图，或单独对已有全图刷新东区。"""
    output=Path(output)
    worlds=output/'worlds'
    meshes=worlds/'meshes'
    if preview is None:preview=bytearray()
    parts,meta=scenes()
    meshes.mkdir(parents=True,exist_ok=True)
    (output/'terrain').mkdir(exist_ok=True)
    meta['geometry']={}
    for part in parts:
        part.ox=OFFSET
        io.meshes(part,preview,meshes)
        meta['geometry'][part.name]=dict(triangles=part.nt,collisions=len(part.coll)+int(bool(part.terrain)),
                                        height_m=round(part.peak,3))
    for name,indices in (('highlands',(0,1,2)),('course',(0,1)),('cave',(0,2))):
        root,world=io.begin(name)
        io.floor(world,0,0,600,600,'east')
        for i in indices:io.add_zone(world,parts[i],True)
        io.output(root,name,worlds)
    root=base if base is not None else ET.parse(worlds/'qinglan.sdf').getroot()
    world=root.find('world')
    # 原城市的所有模型及地理锚点不动。重复生成时仅替换扩建区域。
    for m in world.findall('model'):
        if m.get('name') in (*ZONE_IDS,'east_connector','foundation_east'):
            world.remove(m)
    io.floor(world,OFFSET,0,600,600,'east')
    for part in parts:
        io.add_zone(world,part,False)
    connector=io.model(world,'east_connector',1195,0)
    for i,(size,y,z,col) in enumerate([((10,13.6,.004),0,.035,'#48545b'),((10,.15,.004),0,.039,'#edba57')]):
        io.geo(io.el(connector,'visual',name='join_'+str(i)),('box',(0,y,z,0,0,0),size,col,0),True)
    io.output(root,'qinglan',worlds)
    (output/'terrain'/'sites.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print('地形几何',meta['geometry'])
    return meta


if __name__=='__main__':generate()
