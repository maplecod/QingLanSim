"""自编阿克曼车辆控制器。机械几何来自底盘模块，控制纯函数可直接离线测试。"""
import math
from dataclasses import dataclass
from .car import WHEELBASE as L, TRACK, RADIUS, STEER_LIMIT

# 对最内侧转向节保留 0.02 rad 裕度，再反算中心曲率极限。
HALF=TRACK/2
KMAX=math.tan(STEER_LIMIT-.02)/(L+HALF*math.tan(STEER_LIMIT-.02))
CHANNELS=('steer_left','steer_right','wheel_rl','wheel_rr')

def clip(v,limit):
    return max(-limit,min(limit,v))

def slew(actual,goal,rate,dt):
    return actual+clip(goal-actual,rate*dt)

@dataclass(frozen=True)
class Target:
    steer_left: float=0.
    steer_right: float=0.
    wheel_rl: float=0.
    wheel_rr: float=0.
    def outputs(self):
        return (self.steer_left,self.steer_right,self.wheel_rl,self.wheel_rr)

def distribute(speed,curvature,max_speed,*,length=L,half=HALF,radius=RADIUS,kmax=KMAX):
    """后轴中心速度 m/s、曲率 1/m 转为前轮转角 rad、后轮角速度 rad/s。"""
    k=clip(curvature,kmax)
    left,right=1.-half*k,1.+half*k
    # 达到任一后轮转速上限时，两轮同比缩放，保持瞬时转动中心。
    omega=clip(speed/radius,max_speed/max(left,right))
    return Target(math.atan2(length*k,left),math.atan2(length*k,right),omega*left,omega*right)

class Controller:
    def __init__(self,params):
        self.p=params
        # 使用本机型的后轴参考点和前轮内侧转向限位。旧巡检车保持原几何。
        self.length=params.get('wheelbase',L)
        self.half=params.get('track',TRACK)/2
        self.radius=params.get('radius',RADIUS)
        angle=params.get('steer_limit',STEER_LIMIT)-.02
        if not all(math.isfinite(x) and x>0 for x in (self.length,self.half,self.radius,angle)) or angle>=math.pi/2:
            raise ValueError('车体几何或转角限位无效')
        self.kmax=math.tan(angle)/(self.length+self.half*math.tan(angle))
        self.reset()
    def reset(self):
        self.speed=self.angle=self.integral=0.
        self.request=None
        self.last_odom_sim=None
        self.last_odom_wall=None
        self.target=Target()
    def command(self,v,w,wall):
        if not all(math.isfinite(x) for x in (v,w,wall)):
            self.reset();return
        self.request=(clip(v,self.p['max_linear']),clip(w,self.p['max_angular']),wall)
    def stale(self,wall):
        return (self.request is None or not 0<=wall-self.request[2]<self.p['command_timeout']
                or self.last_odom_wall is None or not 0<=wall-self.last_odom_wall<self.p['odometry_timeout'])
    def emergency_zero(self):
        self.speed=self.angle=self.integral=0.
        self.request=None
        self.target=Target()
        return self.target
    def tick(self,wall):
        # 反馈未到时不驱动。首次启动时最多保留一个尚未过期的命令。
        if self.last_odom_wall is None:return Target()
        return self.emergency_zero() if self.stale(wall) else self.target
    def feedback(self,measured_v,measured_w,sim,wall):
        """仅用递增的仿真时间更新 PI 和限速器，通信超时由单调墙钟处理。"""
        if not all(math.isfinite(x) for x in (measured_v,measured_w,sim,wall)):
            self.reset();return self.target
        prev=self.last_odom_sim
        if prev is not None and sim==prev:return self.tick(wall)
        gap=self.last_odom_wall is not None and not 0<=wall-self.last_odom_wall<self.p['odometry_timeout']
        self.last_odom_sim=sim;self.last_odom_wall=wall
        if gap or (prev is not None and (sim<prev or sim-prev>.4)):
            return self.emergency_zero()
        if self.stale(wall):return self.emergency_zero()
        dt=min(.1,sim-prev) if prev is not None else .02
        p=self.p
        ref,w,_=self.request
        # 车体静止时不做差速原地旋转，换向必须先过零速。
        if abs(ref)<.01:ref=w=0.
        changing=ref*self.speed<0
        goal=0. if changing else ref
        rate=p['max_acceleration'] if abs(goal)>abs(self.speed) else p['max_deceleration']
        self.speed=slew(self.speed,goal,rate,dt)
        k=clip(w/ref,self.kmax) if ref else 0.
        # 横摆角速度的比例修正。倒车时转角对角速度的影响反号。
        if abs(self.speed)>.20 and not changing and ref:
            k=clip(k+.12*(k*self.speed-measured_w)/self.speed,self.kmax)
        if not changing:self.angle=slew(self.angle,math.atan(k*self.length),p['steer_rate'],dt)
        k=math.tan(self.angle)/self.length
        # 车速 PI，带前馈、积分抗饱和、换向与停车清零。
        limit=min(p['max_linear'],self.radius*p['max_wheel_speed']/(1+self.half*abs(k)))
        desired=clip(self.speed,limit)
        if abs(desired)<1.e-7:
            self.integral=0.;output=0.
        else:
            error=desired-measured_v
            u=desired+p['speed_kp']*error
            trial=clip(self.integral+p['speed_ki']*error*dt,.30)
            if abs(u+trial)<limit or (u+trial)*error<=0:
                self.integral=trial
            output=clip(u+self.integral,limit)
            if output*desired<0:output=0.
        self.target=distribute(output,k,p['max_wheel_speed'],length=self.length,half=self.half,
                               radius=self.radius,kmax=self.kmax)
        return self.target
