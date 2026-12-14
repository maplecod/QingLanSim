"""从同一个配置创建 SDF、桥接表和订阅清单。全程不改原场景。"""
from pathlib import Path
import json, math, os
import xml.etree.ElementTree as ET
from qinglan_io.channels import ground
from qinglan_io.ros2_gz import bridge_yaml, ground_interfaces
from .configure import load_config, model, write_xml, save_model, expect, vec, fmt

def package_root():
    local=Path(__file__).resolve().parents[1]
    if (local/'config/rover.toml').is_file(): return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('qinglan_rover'))

def channels(cfg):
    return ground("rover", cfg)


def interfaces(cfg):
    return ground_interfaces(channels(cfg))


def world_file(key):
    """源码和 ROS 安装目录使用相同的 worlds/ 结构，bench 固定读取随包标定场。"""
    src=Path(key).expanduser()
    if src.is_file():
        return src.resolve()
    if src.suffix!='.sdf':
        src=src.with_suffix('.sdf')
    if src.parent!=Path('.'):
        expect(src.is_file(),'找不到场景文件 '+str(src))
        return src.resolve()

    root=package_root()
    if src.name=='bench.sdf':
        bench=root/'worlds'/src
        expect(bench.is_file(),'找不到包内标定场 '+str(bench))
        return bench.resolve()

    expect(not src.stem.startswith('demo_'),'demo_* 已包含载具，请选择基础场景或显式传入 SDF 文件路径')
    override=os.environ.get('QINGLAN_WORLDS_DIR')
    folders=[root/'worlds']
    if override:
        folders.insert(0,Path(override).expanduser())
    for folder in folders:
        candidate=folder/src
        if candidate.is_file():
            return candidate.resolve()
    raise ValueError(f'找不到场景 {src}。请设置 QINGLAN_WORLDS_DIR 指向共享 worlds 目录，'
                     '或传入完整 SDF 文件路径。已搜索 '+', '.join(map(str,folders)))

def default_spawn(src):
    # 独立部署只需 worlds/ 及其网格。完整工程优先读地形生成器输出的位置。
    if src.stem in ('course','highlands','cave'):
        key='cave' if src.stem=='cave' else 'course'
        sites=src.parent.parent/'terrain'/'sites.json'
        if sites.is_file():
            return json.loads(sites.read_text(encoding='utf-8'))[key]['spawn']
        return [0.,18.,.015,90.] if key=='cave' else [-205.,-188.,.015,0.]
    # 运河从岸上出发，山地从西侧道路入口出发。
    x={'canal':-180.,'alpine':-278.}.get(src.stem,0.)
    return [x,0.,.015,0.]

def generate(config,world,out,spawn=None,follow=True,portable=False):
    cfg=load_config(config)
    bridges,streams=interfaces(cfg)
    src=world_file(world);doc=ET.parse(src).getroot()
    worlds=doc.findall('world')
    expect(len(worlds)==1,'场景需恰好包含一个 world 元素')
    w=worlds[0]
    expect(all(m.get('name')!=cfg['vehicle']['name'] for m in w.findall('model')),'场景中已有同名小车')
    # 内置世界的所有路径均相对于原 SDF。缓存位于别处时，换成文件绝对路径。
    for parent in w.iter():
        for uri in parent.findall('uri'):
            val=uri.text.strip()
            if '://' not in val and not Path(val).is_absolute():
                f=(src.parent/val).resolve()
                expect(f.exists(),'缺失资源 '+str(f))
                uri.text=f.as_posix()
    for name,file in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster'),('Sensors','sensors')]:
        if not any(v.get('name','').split('::')[-1]==name for v in w.findall('plugin')):
            a=ET.SubElement(w,'plugin',name='gz::sim::systems::'+name,filename='gz-sim-'+file+'-system')
            if name=='Sensors':ET.SubElement(a,'render_engine').text='ogre2'
    x,y,z,yaw=vec(spawn if spawn is not None else default_spawn(src),'起点 x y z yaw_deg',4)
    m=model(cfg);heading=math.radians(yaw)
    pose=ET.Element('pose');pose.text=fmt([x,y,z,0,0,heading]);m.insert(0,pose);w.append(m)
    if follow:
        # 仅设初始观察位姿。不会锁定游戏相机或改变传感器坐标。
        for plug in w.findall('gui/plugin'):
            if plug.get('filename')!='MinimalScene':continue
            cam=plug.find('camera_pose');a=heading+.59
            if cam is not None:cam.text=fmt([x-2.7*math.cos(a),y-2.7*math.sin(a),z+1.69,0,.49,a])
            for near in plug.findall('camera_clip/near'):near.text='0.035'
    target=Path(out).resolve();target.mkdir(parents=True,exist_ok=True)
    write_xml(doc,target/'sim.sdf')
    (target/'bridge.yaml').write_text(bridge_yaml(bridges),encoding='utf-8')
    manifest=dict(**cfg,world=w.get('name'),spawn=[x,y,z,yaw],outputs=streams)
    (target/'devices.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
    from .rviz import rviz
    (target/'sensors.rviz').write_text(rviz(cfg),encoding='utf-8')
    if not portable: save_model(cfg,target/'model')
    return manifest
