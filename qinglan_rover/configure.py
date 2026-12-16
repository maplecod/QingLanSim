"""统一入口。配置驱动传感器外观、测量、桥接、话题清单和静态坐标系。"""
from __future__ import annotations
import json
import math
from pathlib import Path
import re
try:
    import tomllib
except ImportError:  # Noetic 的系统 Python 3.8
    import tomli as tomllib
import xml.etree.ElementTree as ET
from .chassis import make_chassis, sensor_visual, RADIUS
from .controller import DEFAULTS as MOTION_DEFAULTS, motion_config
from .radar import DEFAULTS as RADAR, RadarModel

DEFAULTS = {
    'lidar': dict(rate=10, min_range=.12, max_range=30, noise_std=.008,
                  horizontal_samples=720, vertical_samples=1, horizontal_fov_deg=360., vertical_fov_deg=0.),
    'mmwave': dict(**RADAR, horizontal_samples=121, vertical_samples=7,
                   horizontal_fov_deg=120., vertical_fov_deg=20.),
    'depth': dict(rate=15, width=640, height=480, horizontal_fov_deg=86.,
                  min_range=.15, max_range=10.),
}
BODY = dict(name='qinglan_rover', **MOTION_DEFAULTS)
ID=re.compile(r'[a-zA-Z][a-zA-Z0-9_]*')
TOPIC=re.compile(r'(/[a-zA-Z_][a-zA-Z0-9_]*)+')
def expect(flag,reason):
    if not flag: raise ValueError(reason)
def numeric(x):return type(x) in (int,float) and math.isfinite(x)
def vec(v,key,n=3):
    expect(isinstance(v,(tuple,list)) and len(v)==n and all(numeric(a) for a in v),
           f'{key} 应包含 {n} 个有限数值')
    return list(v)
def fmt(seq):
    return ' '.join(f'{a:.13g}' for a in seq)
def add(root,k,v):
    e=ET.SubElement(root,k);e.text=str(v);return e

def load_config(path):
    with Path(path).open('rb') as f: return validate(tomllib.load(f))

def validate(cfg):
    expect(isinstance(cfg,dict) and not set(cfg)-{'vehicle','sensors'},'只允许 [vehicle] 和 [[sensors]]')
    vehicle=cfg.get('vehicle',{})
    expect(isinstance(vehicle,dict) and not set(vehicle)-set(BODY),'vehicle 字段无法识别')
    body=motion_config({'name':BODY['name'],**vehicle})
    for key in ('max_linear', 'max_reverse'):
        expect(body[key] <= RADIUS * body['max_wheel_speed'] + 1e-9,
               f"{key} 直行不可达，max_wheel_speed 至少需要 {body[key]/RADIUS:.6f} rad/s")
    expect(isinstance(body['name'],str) and ID.fullmatch(body['name']),'非法车辆名称')
    sensors=cfg.get('sensors',[])
    expect(isinstance(sensors,list),'请用 [[sensors]] 定义列表')
    used={'body_imu','base_link','odom','world','left_wheel','right_wheel','map'}
    topics=set();out=[]
    for slot,item in enumerate(sensors,1):
        expect(isinstance(item,dict),f'第 {slot} 个传感器格式不符')
        kind=item.get('kind');name=item.get('name')
        expect(isinstance(kind,str) and kind in DEFAULTS,f'第 {slot} 个传感器 kind 无效')
        expect(isinstance(name,str) and ID.fullmatch(name),f'第 {slot} 个传感器名称非法')
        unknown=set(item)-set(DEFAULTS[kind])-{'name','topic','xyz','rpy_deg','kind','enabled'}
        expect(not unknown, f'{name} 配置项无法识别 {sorted(unknown)}')
        expect(type(item.get('enabled',True)) is bool,f'{name}.enabled 请填 true 或 false')
        if not item.get('enabled',True):continue
        spec={**DEFAULTS[kind],**item}
        name_set={name}
        if kind=='depth':name_set.add(name+'_optical')
        expect(not (name_set&used),f'{name} 传感器名称或 TF 重名');used.update(name_set)
        spec['frame']=name
        spec['xyz']=vec(item.get('xyz'),name+'.xyz')
        spec['rpy_deg']=vec(item.get('rpy_deg',[0,0,0]),name+'.rpy_deg')
        spec['rpy']=[math.radians(x) for x in spec['rpy_deg']]
        topic=spec.get('topic','/rover/'+name)
        expect(isinstance(topic,str) and TOPIC.fullmatch(topic),f'{name} 需要无尾斜杠的绝对话题前缀')
        expect(topic not in topics,f'话题前缀重复 {topic}')
        topics.add(topic);spec['topic']=topic
        for k in DEFAULTS[kind]:
            expect(numeric(spec[k]),f'{name}.{k} 必须是有限数字')
        expect(0<spec['min_range']<spec['max_range'],name+' 量程无效')
        expect(spec['rate']>0,name+' 频率需为正数')
        f=spec['horizontal_fov_deg']
        if kind=='depth':
            expect(0<f<180,name+' 相机水平视场应在 0 到 180 度之间')
            for k in ['width','height']:expect(type(spec[k]) is int and spec[k]>=2,name+' 图像尺寸无效')
            spec['optical']=name+'_optical'
        else:
            expect(0<f<=360,name+' 水平视场需在 (0,360] 内')
            h,v=spec['horizontal_samples'],spec['vertical_samples']
            expect(type(h) is int and h>1 and type(v) is int and v>=1,name+' 采样数量无效')
            vf=spec['vertical_fov_deg']
            expect((v==1 and vf==0) or (v>1 and 0<vf<180),name+' 单线垂直视场应为 0，多线需为正且小于 180 度')
            expect(spec['noise_std']>=0,name+' 噪声标准差应非负')
            if kind=='mmwave': RadarModel(spec)
        spec['gz']='/gz_rover/'+kind+'/'+name
        out.append(spec)
    return dict(vehicle=body,sensors=out)

def add_sensor(link,s):
    k=s['kind'];depth=k=='depth'
    sensor_visual(link,k,s['name'],s['xyz'],s['rpy'])
    e=ET.SubElement(link,'sensor',name=s['name'],type='rgbd_camera' if depth else 'gpu_lidar')
    add(e,'pose',fmt(s['xyz']+s['rpy']))
    add(e,'topic',s['gz']);add(e,'gz_frame_id',s.get('optical',s['frame']))
    add(e,'update_rate',s['rate']);add(e,'always_on','true');add(e,'visualize','false')
    if depth:
        c=ET.SubElement(e,'camera')
        add(c,'horizontal_fov',fmt([math.radians(s['horizontal_fov_deg'])]))
        image=ET.SubElement(c,'image')
        add(image,'width',s['width']);add(image,'height',s['height']);add(image,'format','R8G8B8')
        clip=ET.SubElement(c,'clip')
        add(clip,'near',s['min_range']);add(clip,'far',s['max_range'])
        add(c,'optical_frame_id',s['optical'])
        # RGBD 按传感器基础话题自动派生 camera_info，避免旧版本的路径重复拼接。
    else:
        ray=ET.SubElement(e,'lidar')
        scan=ET.SubElement(ray,'scan')
        for axis in ['horizontal','vertical']:
            count=s[axis+'_samples'];fov=math.radians(s[axis+'_fov_deg'])
            a=ET.SubElement(scan,axis)
            add(a,'samples',count);add(a,'resolution',1)
            add(a,'min_angle',fmt([-fov/2]))
            # 360° 扫描不重复采样 -π 与 +π。
            add(a,'max_angle',fmt([fov/2-(fov/count if axis=='horizontal' and s['horizontal_fov_deg']==360 else 0)]))
        ranges=ET.SubElement(ray,'range')
        add(ranges,'min',s['min_range']);add(ranges,'max',s['max_range']);add(ranges,'resolution','0.005')
        if k=='lidar' and s['noise_std']>0:
            noise=ET.SubElement(ray,'noise');add(noise,'type','gaussian')
            add(noise,'mean',0);add(noise,'stddev',s['noise_std'])
    return e

def add_body_imu(link):
    """机体系 IMU 固定在 base_link 原点，不进入可增删的 [[sensors]] 清单。"""
    e=ET.SubElement(link,'sensor',name='body_imu',type='imu')
    add(e,'always_on','true')
    add(e,'update_rate',100)
    add(e,'topic','/rover/imu')
    add(e,'gz_frame_id','base_link')
    ET.SubElement(e,'imu')
    return e

def model(cfg):
    m,link=make_chassis(cfg['vehicle']['name'],motion_config(cfg['vehicle']))
    for spec in cfg['sensors']: add_sensor(link,spec)
    add_body_imu(link)
    return m

def write_xml(root,file):
    file=Path(file);file.parent.mkdir(parents=True,exist_ok=True)
    if hasattr(ET, 'indent'):
        ET.indent(root,space='  ')
    ET.ElementTree(root).write(file,encoding='utf-8',xml_declaration=True)

def save_model(cfg,folder):
    folder=Path(folder)
    root=ET.Element('sdf',version='1.9');root.append(model(cfg))
    write_xml(root,folder/'model.sdf')
    meta=ET.Element('model')
    add(meta,'name',cfg['vehicle']['name']);add(meta,'version','1.0')
    ET.SubElement(meta,'sdf',version='1.9').text='model.sdf'
    add(meta,'description','青岚 QL-02 双轮差速车与可配置传感器')
    author=ET.SubElement(meta,'author');add(author,'name','Qinglan')
    write_xml(meta,folder/'model.config')
