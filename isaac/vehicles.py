"""青岚 SDF 模型 → 自包含的 USDA 车辆资产。生成端仅需 Python 标准库。

几何和姿态来自 fleet 模块生成的同一份模型，使用米、千克、Z 轴向上。
每个 link 是独立刚体，只有自由基座 base_link 为关节树根。驱动器在
Joints/<关节名>，USD angular 目标单位为度及度每秒。非相机传感器保留
安装变换和原始参数，实际观测由仿真运行端产生。飞行力和飞控由运行端处理。

此生成器只支持本工程使用的 SDF 子集。遇到未处理的参考系或非对角惯量
会直接报错，不能将其当作任意 SDF 文件的无损转换器。
"""
from __future__ import annotations

from contextlib import contextmanager
import json
from math import cos, degrees, isfinite, pi, sin, sqrt, tan
from pathlib import Path
import re
import xml.etree.ElementTree as ET
from fleet.profiles import LEGS, ROAD


# USD Camera 的本地 X、Y、Z 分别指向 FLU 的 -Y、+Z、-X。
OPTICAL = (.5, .5, -.5, -.5)
IDENTITY = (1., 0., 0., 0.)


def mul(q, p):
    w,x,y,z = q
    a,b,c,d = p
    return (w*a-x*b-y*c-z*d, w*b+x*a+y*d-z*c,
            w*c-x*d+y*a+z*b, w*d+x*c-y*b+z*a)


def inverse(q):
    return q[0], -q[1], -q[2], -q[3]


def rotate(q, v):
    return mul(mul(q, (0., *v)), inverse(q))[1:]


def quat(roll, pitch, yaw):
    # SDF 欧拉角 Rz(yaw) Ry(pitch) Rx(roll)，四元数顺序 wxyz。
    return mul(mul((cos(yaw/2),0,0,sin(yaw/2)), (cos(pitch/2),0,sin(pitch/2),0)),
               (cos(roll/2),sin(roll/2),0,0))


def numbers(raw, length):
    values = tuple(float(v) for v in raw.split())
    if len(values) != length or not all(map(isfinite,values)):
        raise ValueError(f'无效的 {length} 维参数 {raw!r}')
    return values


def pose(element):
    p = element.find('pose')
    if p is None:
        return (0.,0.,0.), IDENTITY
    if p.get('relative_to') or p.get('degrees') in ('1','true'):
        raise ValueError('当前仅支持默认父系下的弧度位姿')
    values = numbers(p.text,6)
    return values[:3], quat(*values[3:])


def scalar(x):
    if not isfinite(x):
        raise ValueError(f'非有限数值 {x}')
    return '0' if abs(x)<1e-13 else f'{x:.12g}'


def vector(values):
    return '(' + ', '.join(scalar(x) for x in values) + ')'


def quote(s):
    return json.dumps(s,ensure_ascii=False)


def ident(name):
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*',name):
        raise ValueError(f'名称不能直接用作 USD 路径 {name!r}')
    return name


def linear(rgb):
    return tuple(x/12.92 if x<=.04045 else ((x+.055)/1.055)**2.4 for x in rgb)


class _Layer:
    def __init__(self, name):
        self.root = '/'+ident(name)
        self.lines = ['#usda 1.0', '(', f'    defaultPrim = "{name}"',
                      '    metersPerUnit = 1', '    kilogramsPerUnit = 1',
                      '    upAxis = "Z"', ')', '']
        self.depth = 0
        self.colors = {}
        self.surfaces = {}

    def emit(self, line):
        self.lines.append('    '*self.depth + line)

    @contextmanager
    def prim(self, kind, name, *apis):
        self.emit(f'def {kind} "{ident(name)}"' + (' (' if apis else ''))
        if apis:
            self.emit('    prepend apiSchemas = '+json.dumps(apis))
            self.emit(')')
        self.emit('{')
        self.depth += 1
        try:
            yield
        finally:
            self.depth -= 1
            self.emit('}')

    def transform(self, xyz, rotation, scale=None):
        self.emit('double3 xformOp:translate = '+vector(xyz))
        self.emit('quatf xformOp:orient = '+vector(rotation))
        ops = ['xformOp:translate','xformOp:orient']
        if scale is not None:
            self.emit('double3 xformOp:scale = '+vector(scale))
            ops.append('xformOp:scale')
        self.emit('uniform token[] xformOpOrder = '+json.dumps(ops))

    def looks(self):
        with self.prim('Scope','Looks'):
            for (rgb,glow),mat in self.colors.items():
                with self.prim('Material',mat):
                    self.emit(f'token outputs:surface.connect = <{self.root}/Looks/{mat}/PBR.outputs:surface>')
                    with self.prim('Shader','PBR'):
                        self.emit('uniform token info:id = "UsdPreviewSurface"')
                        self.emit('color3f inputs:diffuseColor = '+vector(rgb))
                        if any(glow):
                            self.emit('color3f inputs:emissiveColor = '+vector(glow))
                        self.emit('float inputs:roughness = 0.58')
                        self.emit('token outputs:surface')
            for mu,mat in self.surfaces.items():
                with self.prim('Material',mat,'PhysicsMaterialAPI'):
                    self.emit('float physics:staticFriction = '+scalar(mu))
                    self.emit('float physics:dynamicFriction = '+scalar(mu))
                    self.emit('float physics:restitution = 0')

    def shape(self, element, idx):
        collision = element.tag=='collision'
        g = element.find('geometry')[0]
        kind = {'box':'Cube','cylinder':'Cylinder','sphere':'Sphere'}[g.tag]
        # 原模型的装饰件名称包含负号，附带索引后清理为唯一合法标识符。
        name = f"g{idx:04d}_" + re.sub('[^A-Za-z0-9_]','_',element.get('name'))
        apis = ['MaterialBindingAPI']
        if collision:
            apis.append('PhysicsCollisionAPI')
        with self.prim(kind,name,*apis):
            scale = None
            if g.tag=='box':
                self.emit('double size = 1')
                scale = numbers(g.findtext('size'),3)
            else:
                self.emit('double radius = '+scalar(float(g.findtext('radius'))))
                if g.tag=='cylinder':
                    self.emit('uniform token axis = "Z"')
                    self.emit('double height = '+scalar(float(g.findtext('length'))))
            self.transform(*pose(element), scale=scale)
            if collision:
                self.emit('bool physics:collisionEnabled = true')
                self.emit('token visibility = "invisible"')
                self.emit('uniform token purpose = "guide"')
                mu = float(element.findtext('surface/friction/ode/mu','0.7'))
                mat = self.surfaces.setdefault(mu,f'Friction_{len(self.surfaces)}')
                self.emit(f'rel material:binding:physics = <{self.root}/Looks/{mat}>')
            else:
                rgb = linear(numbers(element.findtext('material/diffuse','0.5 0.5 0.5 1'),4)[:3])
                glow = linear(numbers(element.findtext('material/emissive','0 0 0 1'),4)[:3])
                mat = self.colors.setdefault((rgb,glow),f'Paint_{len(self.colors)}')
                self.emit('color3f[] primvars:displayColor = ['+vector(rgb)+']')
                self.emit(f'rel material:binding = <{self.root}/Looks/{mat}>')

    def sensor(self, s):
        name = s.get('name')
        kind = s.get('type')
        cam = s.find('camera')
        xyz, q = pose(s)
        with self.prim('Camera' if cam is not None else 'Xform',name):
            self.transform(xyz, mul(q,OPTICAL) if cam is not None else q)
            self.emit('custom string ql:sensorType = '+quote(kind))
            self.emit('custom string ql:topic = '+quote(s.findtext('topic','')))
            self.emit('custom string ql:frameId = '+quote(s.findtext('gz_frame_id',name)))
            self.emit('custom float ql:updateRate = '+scalar(float(s.findtext('update_rate','0'))))
            if cam is not None:
                width,height = (int(cam.findtext('image/'+a)) for a in ('width','height'))
                fov = float(cam.findtext('horizontal_fov'))
                # 针孔模型，镜片宽 6.4 mm，以场景长度单位的十分之一记录。
                aperture = .064
                self.emit('token projection = "perspective"')
                self.emit('float horizontalAperture = '+scalar(aperture))
                self.emit('float verticalAperture = '+scalar(aperture*height/width))
                self.emit('float focalLength = '+scalar(aperture/(2*tan(fov/2))))
                self.emit('float fStop = 0')
                self.emit('float2 clippingRange = '+vector(float(cam.findtext('clip/'+k)) for k in ('near','far')))
                self.emit(f'custom int2 ql:resolution = ({width}, {height})')
                self.emit('custom float ql:horizontalFov = '+scalar(fov))
            if kind == 'gpu_lidar':
                lidar = s.find('lidar')
                axes = ('horizontal','vertical')
                for axis in axes:
                    data = lidar.find('scan/'+axis)
                    self.emit(f'custom float2 ql:{axis}Angles = '+vector(float(data.findtext(k)) for k in ('min_angle','max_angle')))
                self.emit('custom int2 ql:samples = '+vector(int(lidar.findtext('scan/'+a+'/samples')) for a in axes))
                self.emit('custom float2 ql:range = '+vector(float(lidar.findtext('range/'+a)) for a in ('min','max')))
                self.emit('custom float ql:noiseStd = '+scalar(float(lidar.findtext('noise/stddev','0'))))

    def link(self, link):
        name = link.get('name')
        root = name=='base_link'
        apis = ['PhysicsRigidBodyAPI','PhysicsMassAPI']
        if root:
            apis += ['PhysicsArticulationRootAPI','PhysxArticulationAPI']
        with self.prim('Xform',name,*apis):
            self.transform(*pose(link))
            if root:
                self.emit('bool physxArticulation:enabledSelfCollisions = false')
            i = link.find('inertial')
            if any(abs(float(i.findtext('inertia/'+k,'0')))>1e-12 for k in ('ixy','ixz','iyz')):
                raise ValueError(name+' 惯量需要先做主轴分解')
            mass = float(i.findtext('mass'))
            diag = tuple(float(i.findtext('inertia/'+k)) for k in ('ixx','iyy','izz'))
            if min(mass,*diag)<=0:
                raise ValueError(name+' 质量和惯量必须为正')
            com,axes = pose(i)
            self.emit('bool physics:rigidBodyEnabled = true')
            self.emit('float physics:mass = '+scalar(mass))
            self.emit('point3f physics:centerOfMass = '+vector(com))
            self.emit('float3 physics:diagonalInertia = '+vector(diag))
            self.emit('quatf physics:principalAxes = '+vector(axes))
            for tag,group in (('visual','Visuals'),('collision','Collisions')):
                shapes = link.findall(tag)
                if shapes:
                    with self.prim('Scope',group):
                        for idx,item in enumerate(shapes):
                            self.shape(item,idx)
            for s in link.findall('sensor'):
                self.sensor(s)

    def drive(self, j, command):
        name = j.get('name')
        platform = self.root.removeprefix('/ql_')
        # 初始化增益只用于物理调试。轮速与位置驱动独立，绝不驱动自由滚轮或桨叶。
        if command.get('name').endswith('::DiffDrive'):
            # QL-02 两个关节均绕 +Y，分别接受差速解算后的角速度。
            mode, k, d, maximum = 'velocity', 0., .12, 6.
        elif platform in ROAD or platform in LEGS:
            maximum = float(j.findtext('axis/limit/effort'))
            if maximum <= 0:
                raise ValueError('缺少驱动力矩限制 ' + name)
            # USD 的增益按度和度每秒计。足式机器人继承 SDF 的位置、阻尼及力矩限制。
            if platform in LEGS:
                mode = 'position'
                k = float(command.findtext('p_gain')) * pi/180
                damping = float(j.findtext('axis/dynamics/damping', '0'))
                d = (float(command.findtext('d_gain')) + damping) * pi/180
            elif name.startswith('steer_'):
                # 转向误差 6° 或驱动轮转速误差 2 rad/s 时达到额定力矩。
                mode, k, d = 'position', maximum/6., maximum*pi/360
            else:
                mode, k, d = 'velocity', 0., maximum*pi/360
        elif command.get('name').endswith('::JointController'):
            mode, k, d, maximum = 'velocity', 0., .30, 22.
        elif name.startswith('steer_'):
            mode, k, d, maximum = 'position', 4., .10, 32.
        elif name.startswith('gimbal_'):
            mode, k, d, maximum = 'position', .004, .00006, .035
        else:
            # SDF 的控制面增益按弧度定义，USD 按度定义。
            k = float(command.findtext('p_gain','10'))*pi/180
            d = float(j.findtext('axis/dynamics/damping','1'))*pi/180
            mode, maximum = 'position', .5
        prefix = 'float drive:angular:physics:'
        self.emit('uniform token drive:angular:physics:type = "force"')
        for key,val in [('stiffness',k),('damping',d),('maxForce',maximum),
                        ('targetPosition',0.),('targetVelocity',0.)]:
            self.emit(prefix+key+' = '+scalar(val))
        self.emit('custom string ql:controlMode = '+quote(mode))
        topic = command.findtext('topic') or f"/model{self.root}/"+command.findtext('sub_topic','')
        self.emit('custom string ql:topic = '+quote(topic))

    def joint(self, j, links, command):
        name = j.get('name')
        parent, child = j.findtext('parent'), j.findtext('child')
        kind = {'fixed':'PhysicsFixedJoint','revolute':'PhysicsRevoluteJoint'}[j.get('type')]
        # SDF 关节姿态默认相对于子刚体。两侧锚点需在初始状态下位于同一世界位姿。
        p0,q0 = links[parent]
        p1,q1 = links[child]
        child_pos,child_rot = pose(j)
        q01 = mul(inverse(q0),q1)
        offset = rotate(inverse(q0),tuple(y-x for x,y in zip(p0,p1)))
        parent_pos = tuple(x+y for x,y in zip(offset,rotate(q01,child_pos)))
        parent_rot = mul(q01,child_rot)
        apis = ['PhysicsDriveAPI:angular'] if command is not None else []
        speed = float(j.findtext('axis/limit/velocity','-1'))
        if speed<=0 and command is not None and command.findtext('use_velocity_commands')=='true':
            speed = float(command.findtext('cmd_max','-1'))
        if speed>0:
            apis.append('PhysxJointAPI')
        with self.prim(kind,name,*apis):
            for index,body,xyz,q in ((0,parent,parent_pos,parent_rot),(1,child,child_pos,child_rot)):
                self.emit(f'rel physics:body{index} = <{self.root}/{ident(body)}>')
                self.emit(f'point3f physics:localPos{index} = '+vector(xyz))
                self.emit(f'quatf physics:localRot{index} = '+vector(q))
            self.emit('bool physics:collisionEnabled = false')
            if j.get('type')=='revolute':
                axis = j.find('axis/xyz')
                if axis.get('expressed_in'):
                    raise ValueError(name+' 使用了不支持的外部轴参考系')
                axis_key = {(1.,0.,0.):'X',(0.,1.,0.):'Y',(0.,0.,1.):'Z'}[numbers(axis.text,3)]
                self.emit('uniform token physics:axis = '+quote(axis_key))
                for bound in ('lower','upper'):
                    angle = float(j.findtext('axis/limit/'+bound))
                    if abs(angle)<1e12:
                        self.emit('float physics:'+bound+'Limit = '+scalar(degrees(angle)))
                if speed>0:
                    self.emit('float physxJoint:maxJointVelocity = '+scalar(degrees(speed)))
                if command is not None:
                    self.drive(j,command)


def write_vehicle(model: ET.Element, dest: Path) -> Path:
    """导出单个无世界位姿的模型，可从任意 USD 场景引用其 defaultPrim。"""
    dest = Path(dest)
    layer = _Layer(model.get('name'))
    links = {l.get('name'):pose(l) for l in model.findall('link')}
    if 'base_link' not in links or len(links)!=len(model.findall('link')):
        raise ValueError('需要唯一刚体名称和 base_link')
    drives = {p.findtext('joint_name'):p for p in model.findall('plugin')
              if p.get('name','').split('::')[-1] in ('JointPositionController','JointController')}
    # Gazebo 由一个 DiffDrive 插件控制左右两轮，PhysX 需要两个独立驱动器。
    for plugin in model.findall('plugin'):
        if plugin.get('name','').endswith('::DiffDrive'):
            for side in ('left_joint','right_joint'):
                wheel = plugin.findtext(side)
                if wheel in drives or model.find(f"joint[@name='{wheel}'][@type='revolute']") is None:
                    raise ValueError('差速驱动关节缺失或重复 '+str(wheel))
                drives[wheel] = plugin
    with layer.prim('Xform',model.get('name')):
        for link in model.findall('link'):
            layer.link(link)
        with layer.prim('Scope','Joints'):
            for j in model.findall('joint'):
                layer.joint(j,links,drives.get(j.get('name')))
        layer.looks()
    dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_text('\n'.join(layer.lines)+'\n', encoding='utf-8', newline='\n')
    return dest
