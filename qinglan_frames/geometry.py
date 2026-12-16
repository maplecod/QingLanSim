"""地图、仿真世界与里程计之间的位姿运算。

位置使用米，姿态按 (qx, qy, qz, qw) 排列。仅处理数值，消息读写留在各平台的适配器中。
"""
import math


IDENTITY=(0.,0.,0.,1.)


def checked_pose(p):
    values=tuple(map(float,p))
    if len(values)!=7 or not all(map(math.isfinite,values)):
        raise ValueError('位姿需含七个有限数值')
    norm=math.hypot(*values[3:])
    if abs(norm-1.)>.01:
        raise ValueError('无效姿态四元数')
    return (*values[:3],*(x/norm for x in values[3:]))


def quaternion_product(a,b):
    x,y,z,w=a
    u,v,r,s=b
    return (w*u+x*s+y*r-z*v, w*v+y*s+z*u-x*r, w*r+z*s+x*v-y*u, w*s-x*u-y*v-z*r)


def rotate(q,vector):
    qi=(-q[0],-q[1],-q[2],q[3])
    return quaternion_product(quaternion_product(q,(*vector,0.)),qi)[:3]


def relative_pose(origin, pose):
    """T_origin_body = inverse(T_world_origin) × T_world_body。包含初始三轴旋转。"""
    base = checked_pose(origin)
    current = checked_pose(pose)
    inv = (-base[3], -base[4], -base[5], base[6])
    delta = tuple(current[i] - base[i] for i in range(3))
    return checked_pose((*rotate(inv, delta), *quaternion_product(inv, current[3:])))


def compose_pose(parent, local):
    """T_world_body = T_world_origin × T_origin_body。"""
    base = checked_pose(parent)
    offset = checked_pose(local)
    shifted = rotate(base[3:], offset[:3])
    return checked_pose((*(base[i] + shifted[i] for i in range(3)),
                         *quaternion_product(base[3:], offset[3:])))


def from_spawn(p):
    """将 (x, y, z, 偏航角度数) 转为七元组。"""
    x,y,z,heading=p
    half=math.radians(heading)/2
    return checked_pose((x,y,z,0.,0.,math.sin(half),math.cos(half)))


def in_map(origin,pose):
    # 内置分区与全图轴方向一致，只有平移。绝不能再次叠加出生点。
    p=checked_pose(pose)
    return (*(p[i]+origin[i] for i in range(3)),*p[3:])


def map_to_odom(global_pose,odom):
    """T_map_odom = T_map_base × inverse(T_odom_base)，输入为同一时刻、同一车体原点。"""
    pose=checked_pose(global_pose)
    x,y,z,i,j,k,w=checked_pose(odom)
    q=quaternion_product(pose[3:],(-i,-j,-k,w))
    rotated=rotate(q,(x,y,z))
    return checked_pose((*(pose[n]-rotated[n] for n in range(3)),*q))


def interpolate(a,b,t):
    """按时间比例对两组有效位姿插值，四元数取同一半球后归一化。"""
    sign=1 if sum(x*y for x,y in zip(a[3:],b[3:]))>=0 else -1
    q=[(1-t)*x+t*y*sign for x,y in zip(a[3:],b[3:])]
    norm=sum(x*x for x in q)**.5
    return (*(x+(y-x)*t for x,y in zip(a[:3],b[:3])),*(x/norm for x in q))
