"""差速车的速度限幅与指令超时处理，供 Gazebo 和 Isaac Sim 共用。"""
from math import isfinite


class RoverController:
    """调用方提供单调时钟秒数，仿真暂停期间也能判断指令是否过期。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.last = -float('inf')
        self.values = (0., 0.)

    def command(self, linear, angular, wall):
        """接收前进速度（m/s）与偏航角速度（rad/s），任一非有限值均停车。"""
        self.last = wall
        if not (isfinite(linear) and isfinite(angular)):
            self.values = (0., 0.)
            return
        v, w = self.cfg['max_linear'], self.cfg['max_angular']
        self.values = (float(max(-v, min(v, linear))), float(max(-w, min(w, angular))))

    def sample(self, now):
        """达到超时边界或时钟回退时输出零速。"""
        if 0 <= now - self.last < self.cfg['command_timeout']:
            return self.values
        return (0., 0.)
