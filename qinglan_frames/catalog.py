"""与仿真后端无关的场景原点、出生坐标和导出清单。长度为米，航向参数为度。"""
from functools import lru_cache
import json
import math
from pathlib import Path
try:
    import tomllib
except ImportError:  # Noetic 的系统 Python 3.8
    import tomli as tomllib
from qinglan_io.channels import map_pose


def project_root():
    root = Path(__file__).resolve().parents[1]
    if (root/'maps/zones.json').is_file():
        return root
    # ament 安装后元数据随 ROS 包放在 share 下。
    from qinglan_rover.build import package_root
    return package_root()


@lru_cache(maxsize=1)
def regions():
    source = project_root()/'maps/zones.json'
    records = json.loads(source.read_text(encoding='utf8'))
    return {item['id']: item for item in records if item['id'] != 'network'}


def scene_key(scene):
    """外部同名地图不借用内置分区偏移。带路径时校验实际文件所在目录。"""
    p = Path(scene).expanduser()
    if p.parent != Path('.') or p.is_file():
        if p.resolve() != (project_root()/'worlds'/p.name).resolve():
            return str(p.resolve())
    return p.stem if p.suffix == '.sdf' else str(p)


def zone_key(scene):
    name = scene_key(scene)
    return 'highlands' if name in ('cave','course') else name


def offset(scene):
    zone = regions().get(zone_key(scene))
    return (float(zone['x']),float(zone['y']),0.) if zone else (0.,0.,0.)


def checked(values):
    if not isinstance(values,(tuple,list)) or len(values)!=4 or not all(
            type(x) in (float,int) and math.isfinite(x) for x in values):
        raise ValueError('出生位姿需要 4 个有限数值 X Y Z YAW_DEG')
    return list(map(float, values))


def to_map(scene, local):
    x,y,z,a = checked(local)
    dx,dy,_ = offset(scene)
    return [x+dx,y+dy,z,a]


def to_local(scene, global_pose):
    x,y,z,a = checked(global_pose)
    key = zone_key(scene)
    zones = regions()
    if key not in zones and key!='qinglan':
        raise ValueError(f'{scene} 没有青岚全图配准关系，请改用场景坐标 --spawn')
    # 全图为十二区并集，不能用矩形外包框校验东侧缺口。
    candidates = zones.values() if key=='qinglan' else (zones[key],)
    if not any(r['lower_left'][0] <= x <= r['upper_right'][0] and
               r['lower_left'][1] <= y <= r['upper_right'][1] for r in candidates):
        raise ValueError(f'全图点 ({x:g}, {y:g}) 不在 {scene} 的平面范围内，请核对 docs/MAP.md')
    dx,dy,_ = offset(scene)
    return [x-dx,y-dy,z,a]


def load_spawn(path, kind):
    path=Path(path).expanduser()
    with path.open('rb') as stream:
        row=tomllib.load(stream).get(kind)
    if not isinstance(row,dict) or set(row)!={'world','pose_map'} or not isinstance(row['world'],str):
        raise ValueError(f'{path} 的 [{kind}] 需要 world 和 pose_map 两个字段')
    values=checked(row['pose_map'])
    to_local(row['world'],values)
    return row['world'],values


def add_arguments(parser):
    parser.add_argument('--spawn-map',nargs=4,type=float,metavar=('X','Y','Z','YAW_DEG'),
                        help='用全图 ENU 放置，省略 --world 时加载 qinglan')
    parser.add_argument('--spawn-file',type=Path,help='从 TOML 读取机型的 world 与全图 pose_map')
    parser.add_argument('--no-map-tf',action='store_true',help='不发布地图对齐 TF，保留仿真 map_pose 观测')


def resolve_arguments(parser, opts):
    if sum(v is not None for v in (opts.spawn,opts.spawn_map,opts.spawn_file,opts.site))>1:
        parser.error('--spawn、--spawn-map、--spawn-file 和 --site 只能选择一种')
    try:
        if opts.spawn is not None:
            opts.spawn=checked(opts.spawn)
        if opts.spawn_file is not None:
            if opts.world is not None:
                parser.error('--spawn-file 已指定 world，请移除命令行 --world')
            opts.world,opts.spawn_map=load_spawn(opts.spawn_file,opts.kind)
        if opts.spawn_map is not None:
            if opts.kind in ('map','fleet'):
                parser.error('仅可对单机、单车或 dock 指定全图出生位姿')
            opts.world=opts.world or 'qinglan'
            opts.spawn=to_local(opts.world,opts.spawn_map)
    except (OSError,ValueError) as exc:
        parser.error(str(exc))


def write_manifest(folder, scene, members, *, fixed=False, broadcast_tf=True):
    """两端同一 JSON 结构。记录初始设置，动态观测以上线的 map_pose 为准。"""
    folder=Path(folder)
    key=scene_key(scene)
    aligned = key=='qinglan' or zone_key(scene) in regions()
    agents={}
    members=tuple(members)
    display_only=not members or (fixed and len(members)>2)
    if display_only:
        fixed,broadcast_tf=True,False
    for kind,loc in members:
        agents[kind]=dict(local=checked(loc),map=to_map(scene,loc))
        if not display_only:
            agents[kind]['topic']=map_pose(kind).topic
    data=dict(scene=key,frame_id='map',axes='ENU',position_unit='m',yaw_unit='deg',
              aligned_to_qinglan=aligned,world_origin_in_map=list(offset(scene)),
              fixed=bool(fixed),broadcast_tf=bool(broadcast_tf),agents=agents)
    folder.mkdir(exist_ok=True,parents=True)
    (folder/'coordinates.json').write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    return data
