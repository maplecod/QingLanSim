"""生成独立 SDF 和带模型的青岚世界。无需导入 ROS 或 PX4。"""
from __future__ import annotations
from pathlib import Path
from importlib import import_module
import math,json,os,shutil,tempfile
import xml.etree.ElementTree as ET
from . import sensors,bridge,pad,profiles
from .legged import HEIGHT
from qinglan_frames.catalog import offset, to_map

ROOT=Path(__file__).resolve().parents[1]
VEHICLES=('car','quad','plane','rover') + profiles.NEW
NAME={'rover':'qinglan_rover','car':'ql_car','quad':'ql_quad','plane':'ql_plane'}
DESCRIPTION={'rover':'QL-02 双轮差速小车','car':'前轮阿克曼转向、双后轮独立驱动的四轮巡检小车',
             'quad':'PX4 SITL 四旋翼民用调查平台','plane':'PX4 SITL 高翼民用航测飞机'}
NAME.update({k:'ql_'+k for k in profiles.NEW})
DESCRIPTION.update(sedan='青岚 S · 全尺寸智能轿车',offroad='青岚 X · 高离地越野车',
                   humanoid='青岚 H · 双足人形机器人',quadruped='青岚 Q · 四足机器狗')
DEFAULT_SCENE={'fleet':'qinglan','map':'qinglan','rover':'bench','dock':'lab','car':'lab','quad':'aerial','plane':'airport'}
DEFAULT_SCENE.update({k:"starter" for k in profiles.NEW})
AUTOSTART={'quad':4001,'plane':4003}
REF={'quad':'x500','plane':'rc_cessna'}
DEFAULT_POSE={'rover':(0.,0.,.015,0.),'car':(20.,78.,.015,0.),'quad':(24.,72.,.24,0.),'plane':(-480.,0.,.165,0.)}

DEFAULT_POSE.update({k:(0.,0.,round(HEIGHT.get(k,0.)+.015,6),0.) for k in profiles.NEW})

# 全图中心道路高 0.040 m，八款模型都朝北，按实际比例错开车轮和机翼。
SHOWCASE = (
    ('sedan',    (-6.20,-1.20,.040,90.)),
    ('offroad',  (-3.10,-1.20,.040,90.)),
    ('rover',    (-.92,0.,.040,90.)),
    ('car',      ( .42,0.,.040,90.)),
    ('humanoid', (1.8,0.,HEIGHT['humanoid']+.040,90.)),
    ('quadruped',(2.88,0.,HEIGHT['quadruped']+.040,90.)),
    ('quad',     (4.20,0.,.270,90.)),
    ('plane',    (5.95,0.,.190,90.)),
)

def child(e,key,text,**attrs):
    a=ET.SubElement(e,key,**attrs);a.text=str(text);return a

def xml(path,root):
    path.parent.mkdir(exist_ok=True,parents=True)
    if hasattr(ET, 'indent'):
        ET.indent(root,space='  ')
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)

def plugin(node,filename,cls,**opts):
    block=ET.SubElement(node,'plugin',filename='gz-sim-'+filename+'-system',name='gz::sim::systems::'+cls)
    for k,v in opts.items():child(block,k,v)
    return block

def vehicle_model(kind,config=None):
    if kind=='rover':
        from qinglan_rover.configure import load_config,model
        return model(load_config(config or ROOT/'config/rover.toml'))
    if kind in profiles.NEW:
        if kind in profiles.ROAD:
            from .road import build
        else:
            from .legged import build
        m=build(kind)
    else:
        m=import_module('.'+kind,__package__).build()
    assert m.get('name')==NAME[kind]
    if kind=='car' or kind in profiles.NEW:
        legacy = kind=='car'
        cfg=sensors.load_config(config or ROOT/'config/car.toml') if legacy else profiles.load(kind,config)
        base=m.find("link[@name='base_link']")
        for device in cfg['sensors']:
            sensors.add_sensor(base,device,bracket=legacy)
        prefix='/'+kind
        if not legacy:
            imu=ET.SubElement(base,'sensor',name='body_imu',type='imu')
            for key,val in [('always_on','true'),('update_rate',100),('topic',prefix+'/imu'),
                            ('gz_frame_id','base_link')]:
                child(imu,key,val)
            ET.SubElement(imu,'imu')
        if kind in profiles.LEGS:
            from .articulation import joint_table
            for j in joint_table(kind):
                # 输出为力矩，关节速度与角限位由模型提供。零位为双足/四足自然站姿。
                effort=j['effort']
                plugin(m,'joint-position-controller','JointPositionController',joint_name=j['name'],
                       topic=prefix+'/actuator/'+j['name'],p_gain=effort*8.,i_gain=0.,
                       d_gain=effort*.19,cmd_min=-effort,cmd_max=effort,initial_position=0.)
            plugin(m,'joint-state-publisher','JointStatePublisher',topic=prefix+'/joint_states')
        else:
            # 仅驱动执行关节，阿克曼几何与速度反馈由独立控制器处理。
            for joint in ('steer_left','steer_right'):
                limit = float(m.findtext(f"joint[@name='{joint}']/axis/limit/velocity"))
                plugin(m,'joint-position-controller','JointPositionController',joint_name=joint,
                       topic=prefix+'/actuator/'+joint,use_velocity_commands='true',cmd_min=-limit,cmd_max=limit,initial_position=0.)
            for joint in ('wheel_rl','wheel_rr'):
                plugin(m,'joint-controller','JointController',joint_name=joint,topic=prefix+'/actuator/'+joint,
                       use_force_commands='false',initial_velocity=0.)
        plugin(m,'odometry-publisher','OdometryPublisher',odom_frame='odom',robot_base_frame='base_link',
               odom_publish_frequency=50,odom_topic=prefix+'/odom',tf_topic=prefix+'/tf',dimensions=3)
    else:
        # 单机作用域位姿只用于同步显示。PX4 和 Gazebo 仍是飞机运动的唯一来源。
        plugin(m,'pose-publisher','PosePublisher',publish_link_pose='true',publish_model_pose='true',
               publish_nested_model_pose='false',use_pose_vector_msg='true',
               static_publisher='false',update_frequency=60)
    return m

def model_files(kind,folder,m):
    root=ET.Element('sdf',version='1.9');root.append(m)
    xml(folder/'model.sdf',root)
    meta=ET.Element('model')
    child(meta,'name',NAME[kind]);child(meta,'version','1.0')
    child(meta,'sdf','model.sdf',version='1.9')
    author=ET.SubElement(meta,'author');child(author,'name','Qinglan')
    child(meta,'description',DESCRIPTION[kind])
    xml(folder/'model.config',meta)

def car_files(config,out,with_quad=False,kind='car'):
    cfg=(profiles.load(kind,config) if kind in profiles.NEW else
         sensors.load_config(config or ROOT/'config/car.toml'))
    channels,outputs=bridge.interfaces(cfg,kind)
    if with_quad:channels=bridge.aircraft('quad',channels)
    out.mkdir(parents=True,exist_ok=True)
    (out/'bridge.yaml').write_text(bridge.bridge_yaml(channels),encoding='utf8')
    (out/'devices.json').write_text(json.dumps({**cfg,'outputs':outputs},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')

def export(kind):
    folder=ROOT/'models'/NAME[kind]
    if kind=='rover':
        from qinglan_rover.configure import load_config,save_model
        from qinglan_rover.build import generate
        cfg=ROOT/'config/rover.toml'
        save_model(load_config(cfg),folder)
        generate(cfg,ROOT/'worlds/bench.sdf',ROOT/'ros2/example',portable=True)
        print(kind,folder.name)
        return
    m=vehicle_model(kind)
    model_files(kind,folder,m)
    if kind in profiles.NEW:
        car_files(None,folder,kind=kind)
    elif kind=='car':
        car_files(None,ROOT/'config')
        pad.reference_png(ROOT/'docs/images/QL-PAD-01.png')
    else:
        table=bridge.aircraft(kind)
        (ROOT/'config'/f'{kind}_bridge.yaml').write_text(bridge.bridge_yaml(table),encoding='utf8')
    print(kind,len(m.findall('link')),'links',len(m.findall('joint')),'joints',len(m.findall('.//visual')),'visuals')

def scene_file(value):
    f=Path(value).expanduser()
    if f.is_file():return f.resolve()
    if f.parent==Path('.') and f.stem.startswith('demo_'):
        raise ValueError('demo_* 已预装载具，请选择静态地图或显式指定路径')
    if f.suffix!='.sdf':f=f.with_suffix('.sdf')
    f=ROOT/'worlds'/f
    if not f.is_file():raise ValueError('找不到地图 '+str(f))
    return f.resolve()

def ensure_systems(w,kind,px4):
    systems=[('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),
             ('sensors','Sensors'),('imu','Imu'),('magnetometer','Magnetometer'),('air-pressure','AirPressure'),
             ('navsat','NavSat'),('air-speed','AirSpeed'),('contact','Contact')]
    if kind in ('quad','plane','dock'):systems.extend([('apply-link-wrench','ApplyLinkWrench'),('wind-effects','WindEffects')])
    for fn,key in systems:
        if not any(p.get('name','').split('::')[-1]==key for p in w.findall('plugin')):
            plugin(w,fn,key,**({'render_engine':'ogre2'} if key=='Sensors' else {}))
    if kind in ('quad','plane','dock') and px4:
        server=Path(px4)/'src/modules/simulation/gz_bridge/server.config'
        if server.is_file():
            root=ET.parse(server)
            # 某些版本明确指定磁场单位与坐标方向。只同步对应版本中有定义的选项。
            for block in root.iter('plugin'):
                if not block.get('name','').endswith('::Magnetometer'):continue
                mag=w.find("plugin[@name='gz::sim::systems::Magnetometer']")
                if mag is None:continue
                for key in ['use_units_gauss','use_earth_frame_ned']:
                    val=block.findtext(key)
                    if val is not None:
                        old=mag.find(key)
                        if old is not None:mag.remove(old)
                        child(mag,key,val)

def landing_surface(kind,w,scene):
    # 原图把铺装画在 z=0 地面上方数厘米，为机轮和滑橇补上对应的有效接触高度。
    if kind not in AUTOSTART or scene not in (DEFAULT_SCENE[kind],'qinglan'):return 0.
    x,y=offset(DEFAULT_SCENE[kind])[:2] if scene=='qinglan' else (0.,0.)
    z=.032 if kind=='plane' else .072
    if kind=='quad':x+=24.;y+=72.
    p=ET.SubElement(w,'model',name='ql_contact_surface')
    child(p,'static','true')
    child(p,'pose',sensors.fmt([x,y,z/2,0,0,0]))
    c=ET.SubElement(ET.SubElement(p,'link',name='surface'),'collision',name='pavement')
    g=ET.SubElement(c,'geometry')
    if kind=='plane':child(ET.SubElement(g,'box'),'size',sensors.fmt((1100,42,z)))
    else:
        d=ET.SubElement(g,'cylinder');child(d,'radius',10);child(d,'length',z)
    return z

def spawn_for(kind,scene,extra=0):
    if kind in profiles.NEW:
        z=DEFAULT_POSE[kind][2]
        if scene in ('lab','qinglan'):
            # 公路车从宽门车道开始，避开 1.20 m 的小车通道。
            loc=(20.,100. if kind in profiles.ROAD else 78.,z,0.)
            return list(to_map('lab',loc) if scene=='qinglan' else loc)
    if scene in [DEFAULT_SCENE[kind],'qinglan']:
        x,y,z,a=DEFAULT_POSE[kind]
        if scene=='qinglan':return to_map(DEFAULT_SCENE[kind],(x,y,z+extra,a))
        return [x,y,z+extra,a]
    if scene in ('highlands','cave','course'):
        key='cave' if scene=='cave' else 'course'
        data=json.loads((ROOT/'terrain/sites.json').read_text(encoding='utf8'))
        x,y,_,yaw=data[key]['spawn']
        return [x,y,DEFAULT_POSE[kind][2],yaw]
    # 非默认分区仅标出起始放置点，不意味着适用于固定翼滑跑。
    x,y={'canal':(-180.,0.),'alpine':(-278.,0.)}.get(scene,(0.,0.))
    return [x,y,DEFAULT_POSE[kind][2],0.]

def place(w,model,xyz,heading,fixed=False):
    pos=ET.Element('pose')
    pos.text=sensors.fmt([*xyz,0,0,heading])
    model.insert(0,pos)
    if fixed:
        # 标定模式将车和四旋翼固连在世界中，关闭所有执行器。
        model.find('static').text='true'
        for p in model.findall('plugin'):model.remove(p)
    w.append(model)


def quad_pose_on_car(pose,mode,pad_distance=1.):
    """按车体系定义初始位姿。联合场景的 --spawn 始终指定车的后轴地面投影。"""
    x,y,z,yaw=pose
    a=math.radians(yaw)
    dx,dy,deck=pad.CENTER
    if mode=='beside':
        dy+=2.
        h=.24
    elif mode=='pad':
        h=deck+.23+.006  # 滑橇底到平台预留 6 mm
    elif mode=='check':
        if not .1<=pad_distance<=15.:
            raise ValueError('验码距离必须在 0.1 到 15 米之间')
        h=deck+.148+pad_distance  # 距离相对光心，非四旋翼模型原点
    else:
        raise ValueError('未知联合场景模式')
    return [x+dx*math.cos(a)-dy*math.sin(a),y+dx*math.sin(a)+dy*math.cos(a),z+h,yaw]


def build_rover(out,world,config,pose,overview,portable):
    """ROS 包和统一入口复用同一套车体、传感器、桥接表和初始位置。"""
    from qinglan_rover.build import generate,world_file
    src=world_file(world)
    target=Path(out).resolve()
    cfg=config or ROOT/'config/rover.toml'
    with tempfile.TemporaryDirectory(prefix='ql_rover_') as folder:
        tmp=Path(folder) if portable else target
        manifest=generate(cfg,src,tmp,pose,not overview,portable=portable)
        doc=ET.parse(tmp/'sim.sdf').getroot()
        ensure_systems(doc.find('world'),'rover',None)
        if portable:
            # 发布场景始终引用同一份 meshes，不记录构建机路径。
            for uri in doc.iter('uri'):
                if Path(uri.text).is_absolute():
                    uri.text=Path(os.path.relpath(uri.text,target)).as_posix()
            dest=target/'demo_rover.sdf'
        else:
            dest=tmp/'sim.sdf'
            # 保留差速车独立工具原有的 model/ 输出，同时提供统一命名的载具目录。
            for name in ('model.sdf','model.config'):
                alias=tmp/NAME['rover']/name
                alias.parent.mkdir(exist_ok=True)
                shutil.copyfile(tmp/'model'/name,alias)
        xml(dest,doc)
        return dest,manifest['world'],manifest['spawn']


def build_world(kind,out,world=None,config=None,pose=None,px4=None,overview=False,portable=False,dock_start='pad',pad_distance=1.):
    if kind=='rover':
        return build_rover(out,world or DEFAULT_SCENE[kind],config,pose,overview,portable)
    src=scene_file(world or DEFAULT_SCENE[kind])
    root=ET.parse(src).getroot()
    if len(root.findall('world'))!=1:raise ValueError('请给出单个 SDF 世界')
    w=root.find('world')
    dock=kind=='dock'
    body='car' if dock else kind
    members=('car','quad') if dock else (() if kind in ('map','fleet') else (kind,))
    for member in members:
        if w.find("model[@name='"+NAME[member]+"']") is not None:raise ValueError('场景中存在同名模型 '+NAME[member])
    for u in w.iter('uri'):
        raw=u.text.strip()
        if '://' in raw or Path(raw).is_absolute():continue
        loc=(src.parent/raw).resolve()
        if not loc.exists():raise FileNotFoundError(loc)
        if not portable:u.text=loc.as_posix()
    if kind in ('map','fleet'):
        if kind=='fleet':
            if src!=(ROOT/'worlds/qinglan.sdf').resolve() or pose or config:
                raise ValueError('八款模型同场展示固定使用 qinglan 全图中心')
            for item,loc in SHOWCASE:
                model=vehicle_model(item)
                for link in model.findall('link'):
                    for sensor in link.findall('sensor'):
                        link.remove(sensor)
                place(w,model,loc[:3],math.radians(loc[3]),fixed=True)
            if not overview:
                w.find("gui/plugin[@filename='MinimalScene']/camera_pose").text='4.8 15 6.7 0 .38 -1.88'
        dest=Path(out)/'sim.sdf'
        xml(dest,root)
        return dest,w.get('name'),None
    ensure_systems(w,kind,px4)
    dz=landing_surface(body,w,src.stem)
    x,y,z,yaw=sensors.vec(pose if pose is not None else spawn_for(body,src.stem,dz),'spawn',4)
    heading=math.radians(yaw)
    fixed=dock and dock_start=='check'
    place(w,vehicle_model(body,config),[x,y,z],heading,fixed)
    if dock:
        pos=quad_pose_on_car([x,y,z,yaw],dock_start,pad_distance)
        place(w,vehicle_model('quad'),pos[:3],heading,fixed)
    if not overview:
        dist,h,angle={'sedan':(8.,3.35,.29),'offroad':(8.,3.85,.31),'humanoid':(3.,1.25,.39),'quadruped':(2.,.7,.33),'dock':(4.,2.95,.47),'car':(3.7,2.15,.47),'quad':(2.3,1.45,.56),'plane':(3.6,1.60,.40)}[kind]
        a=heading+.6
        for pl in w.findall('gui/plugin'):
            if pl.get('filename')!='MinimalScene':continue
            cam=pl.find('camera_pose')
            if cam is not None:cam.text=sensors.fmt([x-dist*math.cos(a),y-dist*math.sin(a),z+h,0,angle,a])
            near=pl.find('camera_clip/near')
            if near is not None:near.text='.025'
    out=Path(out)
    label='pad_check' if fixed else kind
    dest=out/(('demo_'+label+'.sdf') if portable else 'sim.sdf')
    xml(dest,root)
    if not portable:
        if (body=='car' or body in profiles.NEW) and not fixed:car_files(config,out,dock,body)
        else:
            channels=bridge.aircraft('quad' if fixed else kind)
            (out/'bridge.yaml').write_text(bridge.bridge_yaml(channels),encoding='utf8')
        for member in members:
            model_files(member,out/NAME[member],vehicle_model(member,config))
    return dest,w.get('name'),[x,y,z,yaw]
