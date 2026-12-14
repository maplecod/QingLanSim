"""用青岚现有的米制 SDF、COLLADA、STL 与载具定义生成可移植 OpenUSD 场景。
仅处理本工程自产的网格布局和静态地图，遇到不支持的外部资产应先适配。
"""
from __future__ import annotations
import hashlib
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from fleet.assemble import SHOWCASE, ROOT, NAME, VEHICLES, vehicle_model, DEFAULT_SCENE, spawn_for, quad_pose_on_car
from fleet.profiles import NEW
from .vehicles import _Layer, ident, pose, quat, scalar, vector, linear, write_vehicle

BASE=ROOT/'isaac'
STAGES=BASE/'stages'
ASSETS=BASE/'assets'
WORLDS=ROOT/'worlds'


def dae_groups(path):
    """同源 COLLADA 以位置和法线双索引记录三角形，按材质重排位置。"""
    root=ET.parse(path).getroot()
    for elem in root.iter():
        elem.tag=elem.tag.rsplit('}',1)[-1]
    assert root.findtext('asset/up_axis')=='Z_UP' and root.find('asset/unit').get('meter')=='1'
    mesh=root.find('library_geometries/geometry/mesh')
    raw=mesh.findtext("source[@id='pos']/float_array").split()
    if len(raw)%3:raise ValueError(path)
    positions=list(zip(*[iter(raw)]*3))
    for tri in mesh.findall('triangles'):
        raw_indices=tri.findtext('p').split()
        if len(raw_indices)!=int(tri.get('count'))*6:raise ValueError(str(path)+' 非青岚网格')
        packed={}
        idx=[packed.setdefault(int(v),len(packed)) for v in raw_indices[0::2]]
        colors=bytes.fromhex(tri.get('material').removeprefix('sym'))
        yield [positions[j] for j in packed],idx,linear(c/255 for c in colors)


def stl_geometry(path):
    data=path.read_bytes()
    size=struct.unpack_from('<I',data,80)[0]
    if len(data)!=84+50*size:raise ValueError('无效的碰撞 STL '+str(path))
    table={};indices=[]
    for tri in struct.iter_unpack('<12fH',data[84:]):
        for i in (3,6,9):
            indices.append(table.setdefault(tri[i:i+3],len(table)))
    return [tuple(map(scalar,p)) for p in table],indices


def surface(layer,name,points,indices,color=None):
    """以独立的三角网格保留山洞开口，不对整个山体做凸包。"""
    physics=color is None
    attrs=('PhysicsCollisionAPI','PhysicsMeshCollisionAPI') if physics else ('MaterialBindingAPI',)
    with layer.prim('Mesh',name,*attrs):
        layer.emit('uniform token subdivisionScheme = "none"')
        layer.emit('uniform bool doubleSided = true')
        layer.emit('point3f[] points = ['+', '.join('('+', '.join(pt)+')' for pt in points)+']')
        layer.emit('int[] faceVertexCounts = ['+', '.join(['3']*(len(indices)//3))+']')
        layer.emit('int[] faceVertexIndices = ['+', '.join(map(str,indices))+']')
        if physics:
            layer.emit('uniform token physics:approximation = "none"')
            layer.emit('bool physics:collisionEnabled = true')
            layer.emit('token visibility = "invisible"')
            layer.emit('uniform token purpose = "guide"')
        else:
            key=layer.colors.setdefault((color,(0.,0.,0.)),'Paint_'+str(len(layer.colors)))
            layer.emit('color3f[] primvars:displayColor = ['+vector(color)+']')
            layer.emit(f'rel material:binding = <{layer.root}/Looks/{key}>')


def save(layer, dest):
    dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_text('\n'.join(layer.lines)+'\n',encoding='utf8',newline='\n')


def tile(model, target):
    out=_Layer('Tile')
    count=0
    with out.prim('Xform','Tile'):
        for k,link in enumerate(model.findall('link')):
            with out.prim('Xform','body_'+str(k)):
                out.transform(*pose(link))
                for tag in ('visual','collision'):
                    with out.prim('Scope',tag.title()+'s'):
                        for n,obj in enumerate(link.findall(tag)):
                            uri=obj.findtext('geometry/mesh/uri')
                            if uri is None:
                                out.shape(obj,n)
                                continue
                            path=WORLDS/uri
                            with out.prim('Xform','mesh_'+str(n)):
                                out.transform(*pose(obj))
                                if tag=='visual' and path.suffix=='.dae':
                                    for i,(points,indices,rgb) in enumerate(dae_groups(path)):
                                        surface(out,'part_'+str(i),points,indices,rgb)
                                        count+=len(indices)//3
                                elif tag=='collision' and path.suffix=='.stl':
                                    surface(out,'surface',*stl_geometry(path))
                                else:raise ValueError('需适配网格 '+str(path))
        out.looks()
    save(out,target)
    return dict(triangles=count,collisions=len(model.findall('link/collision')))


def ref(out,name,url,where,parked=None):
    out.emit(f'def Xform "{ident(name)}" (')
    out.emit('    prepend references = @'+url+'@')
    out.emit(')')
    out.emit('{')
    out.depth+=1
    out.transform(*where)
    if parked is not None:
        # 仅在展示、验码层停用关节和刚体，保留相机和原始模型的动力学定义。
        out.emit('over "Joints" (active = false) {}')
        for link in parked.findall('link'):
            out.emit('over "'+ident(link.get('name'))+'" (')
            out.emit('    delete apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsArticulationRootAPI", "PhysxArticulationAPI"]')
            out.emit(')')
            out.emit('{')
            out.emit('    bool physics:rigidBodyEnabled = false')
            out.emit('}')
    out.depth-=1
    out.emit('}')


def lighting(out,view):
    # 通过同一份 Gazebo 初始观察位姿建立 USD Camera。
    with out.prim('DomeLight','Sky'):
        out.emit('float inputs:intensity = 450')
        out.emit('color3f inputs:color = (0.81, 0.89, 1)')
    with out.prim('DistantLight','Sun'):
        out.emit('float inputs:intensity = 3000')
        out.emit('float inputs:angle = 0.75')
        out.emit('color3f inputs:color = (1, 0.945, 0.86)')
        out.transform((0,0,0),quat(.47,-.32,.25))
    with out.prim('Camera','Overview'):
        x,y,z,_,pitch,yaw=view
        out.transform((x,y,z),quat(math.pi/2-pitch,0,yaw-math.pi/2))
        out.emit('float focalLength = 15')
        out.emit('float2 clippingRange = (0.025, 14000)')
    with out.prim('PhysicsScene','physicsScene','PhysxSceneAPI'):
        out.emit('vector3f physics:gravityDirection = (0, 0, -1)')
        out.emit('float physics:gravityMagnitude = 9.80665')
        out.emit('uint physxScene:timeStepsPerSecond = 200')
        out.emit('bool physxScene:enableSceneQuerySupport = true')
        out.emit('bool physxScene:enableGPUDynamics = false')
        out.emit('uniform token physxScene:broadphaseType = "MBP"')


def world_layer(scene, cache, index):
    world=ET.parse(scene).find('world')
    layer=_Layer('World')
    tiles=[]
    with layer.prim('Xform','World'):
        lighting(layer,tuple(map(float,world.findtext('gui/plugin/camera_pose').split())))
        with layer.prim('Xform','Map'):
            for m in world.findall('model'):
                if m.findtext('static')!='true':raise ValueError('地图中存在动态物体 '+str(scene))
                key=ident(m.get('name'))
                # 分区与全图仅世界位姿不同。地基同名但尺寸可能不同，按内容区分。
                digest=hashlib.sha256(''.join(ET.tostring(link,encoding='unicode').strip()
                                             for link in m.findall('link')).encode()).hexdigest()[:12]
                file=f'{key}_{digest}.usda'
                if file not in cache:
                    cache[file]=tile(m,ASSETS/'map'/file)
                ref(layer,key,'../assets/map/'+file,pose(m))
                tiles.append(file)
    save(layer,STAGES/(scene.stem+'.usda'))
    index[scene.stem]=dict(tiles=tiles,collisions=sum(cache[f]['collisions'] for f in tiles),
                           triangles=sum(cache[f]['triangles'] for f in tiles))


def single_file(scene, table, output):
    """将自产的静态地块直接写入入口层，便于只传一个文件预览越野区。"""
    world=ET.parse(WORLDS/(scene+'.sdf')).find('world')
    layer=_Layer('World')
    with layer.prim('Xform','World'):
        lighting(layer,tuple(map(float,world.findtext('gui/plugin/camera_pose').split())))
        with layer.prim('Xform','Map'):
            for model,filename in zip(world.findall('model'),table['tiles'],strict=True):
                name=ident(model.get('name'))
                nested=(ASSETS/'map'/filename).read_text(encoding='utf8')
                start='def Xform "Tile"\n{\n'
                if not nested.endswith('}\n') or nested.count(start)!=1:
                    raise ValueError('不是本工程的标准地图块 '+filename)
                content=nested.split(start,1)[1][:-2]
                with layer.prim('Xform',name):
                    layer.transform(*pose(model))
                    for line in content.replace('</Tile/',f'</World/Map/{name}/').splitlines():
                        layer.emit(line)
    save(layer,output)


def asset_reference(source, folder):
    """工程内的 USD 始终使用相对路径，跨盘的本机临时导出只能使用绝对路径。"""
    import os
    try:
        return Path(os.path.relpath(source, folder)).as_posix()
    except ValueError:
        if source.drive == folder.drive:
            raise
        return source.resolve().as_posix()


def validate_dock(kind, start, distance):
    """命令行和直接构建场景共用验码模式约束。"""
    if start is not None and (kind!='dock' or start not in ('pad','check')):
        raise ValueError('--start 仅支持 dock 的 pad 或 check 模式')
    if distance is not None:
        if start!='check':
            raise ValueError('--pad-distance 仅适用于 dock --start check')
        if not .1<=distance<=15.:
            raise ValueError('--pad-distance 必须为 0.1～15 米的有限数值')


def write_stage(scene, kind, path, placement=None, config=None, *, dock_start=None, pad_distance=None):
    """引用公共地图和一个或多个模型，入口不复制全场景网格。"""
    validate_dock(kind,dock_start,pad_distance)
    path=Path(path)
    if not scene.isidentifier() or scene.startswith('demo_') or not (STAGES/(scene+'.usda')).is_file():
        raise ValueError('请选择已导出的分区或全图')
    if kind not in (*VEHICLES,'dock','fleet'):raise ValueError(kind)
    if kind=='fleet':
        if scene!='qinglan' or config or placement:
            raise ValueError('八款模型展示固定使用全图中心')
        dz=0.
        members=list(SHOWCASE)
    else:
        body='car' if kind=='dock' else kind
        dz=(.072 if body=='quad' else .032 if body=='plane' else 0.) if scene in ('qinglan',DEFAULT_SCENE[body]) else 0.
        p=placement or spawn_for(body,scene,dz)
        members=[(body,p)]
        if kind=='dock':
            distance=1. if pad_distance is None else pad_distance
            members.append(('quad',quad_pose_on_car(p,dock_start or 'pad',distance)))
    out=_Layer('World')
    def rel(part):return asset_reference(part,path.parent)
    out.emit('def Xform "World" (')
    out.emit('    prepend references = @'+rel(STAGES/(scene+'.usda'))+'@')
    out.emit(')')
    out.emit('{')
    out.depth+=1
    if dz:
        # 同步原 SDF 的实体起降面，地图图层独立于载具。
        from fleet.assemble import landing_surface
        stub=ET.Element('world')
        landing_surface(body,stub,scene)
        contact=stub.find('model')
        with out.prim('Xform','LandingSurface'):
            out.transform(*pose(contact))
            out.shape(contact.find('link/collision'),0)
        out.looks()
    for typ,loc in members:
        name=NAME[typ]
        source=ASSETS/(name+'.usda')
        if typ=='rover' or (typ in ('car', *NEW) and config):
            model=vehicle_model(typ,config)
            name=model.get('name')
            if name in ('Map','Overview','physicsScene','Sky','Sun','Looks'):
                raise ValueError('车名与场景节点冲突 '+name)
            if config:
                source=path.parent/f'configured_{typ}.usda'
                write_vehicle(model,source)
        parked=vehicle_model(typ,config) if kind=='fleet' or dock_start=='check' else None
        ref(out,name,rel(source),(loc[:3],quat(0,0,math.radians(loc[3]))),parked)
    out.depth-=1
    out.emit('}')
    save(out,path)
    return members


def generate():
    cache={}; maps={}
    for src in sorted(WORLDS.glob('*.sdf')):
        if src.name.startswith('demo_'):continue
        world_layer(src,cache,maps)
        print('USD',src.stem,maps[src.stem]['collisions'],'colliders',flush=True)
    for kind in VEHICLES:
        write_vehicle(vehicle_model(kind),ASSETS/(NAME[kind]+'.usda'))
    demos={}
    for kind,scene in [('rover','bench'),('car','highlands'),('car','cave'),('car','course'),('car','lab'),('quad','aerial'),
                       ('plane','airport'),('dock','highlands'), *((k, DEFAULT_SCENE[k]) for k in NEW)]:
        name='demo_'+kind+'_'+scene
        demos[name]=write_stage(scene,kind,STAGES/(name+'.usda'))
    single_file('highlands',maps['highlands'],BASE/'Qinglan_Highlands.usda')
    from fleet.bridge import aircraft,bridge_yaml
    controls=[b for b in aircraft('plane') if b['ros_topic_name'].endswith(('_cmd','joint_states'))]
    (ROOT/'config'/'mirror_gimbal.yaml').write_text(bridge_yaml(controls),encoding='utf8')
    (BASE/'manifest.json').write_text(json.dumps(dict(maps=maps,assets=cache,demos=demos),
                                           ensure_ascii=False,indent=2)+'\n',encoding='utf8')


if __name__=='__main__':generate()
