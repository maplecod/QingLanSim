"""Isaac Sim 5.1 本地会话。所有 PhysX 和 ROS 操作都由 Kit 主循环串行调用。"""
import time

from fleet.assemble import NAME
from qinglan_frames.geometry import checked_pose, from_spawn


def _vector(value, size):
    if (not isinstance(value, (list, tuple)) or len(value) != size or
            not all(type(x) in (int, float) and -3.4e38 <= x <= 3.4e38 for x in value)):
        raise ValueError(f'Isaac 快照需要 {size} 个有限数值')
    return tuple(map(float, value))


def _pose(value):
    return checked_pose(_vector(value, 7))


def _batch(values):
    import numpy as np
    return np.asarray([values], dtype=np.float32)


def _open_view(path, kind):
    from isaacsim.core.prims import Articulation
    # 每个载具以 base_link 为 PhysX 关节树根。不要改写导出层上的变换顺序。
    view = Articulation(prim_paths_expr=path, name='ql_state_' + kind, reset_xform_properties=False)
    view.initialize()
    return view


class IsaacLifecycle:
    """同一物理场景内的开关机、复位与断点。关节角为 rad，快照四元数为 xyzw。"""
    def __init__(self, world, members, driver, sensors, mirror, flight):
        self.world, self.driver, self.sensors = world, driver, sensors
        self.mirror, self.flight = mirror, flight
        self.frames = {obj.kind: obj for obj in (driver, flight) if obj is not None}
        self.home = {kind: from_spawn(spawn) for kind, spawn in members}
        self.views = {}
        self.active = False

    def _view(self, kind):
        if self.mirror is not None:
            raise RuntimeError('只读飞行镜像不能保存或恢复 Gazebo / PX4 的现场')
        view = self.views.get(kind)
        if view is None or not view.is_physics_handle_valid():
            base = self.driver.base if self.driver and self.driver.kind == kind else '/World/'+NAME[kind]+'/'
            view = _open_view(base + 'base_link', kind)
            if not view.is_physics_handle_valid() or view.count != 1:
                raise RuntimeError('无法定位唯一的 Isaac 刚体 ' + kind)
            self.views[kind] = view
        return view

    def suspend(self):
        """同时用于界面暂停和会话暂停，关闭控制订阅并清空过期输入。"""
        self.active = False
        if self.driver is not None:
            self.driver.suspend()
        if self.flight is not None:
            self.flight.prev = None

    def pause(self):
        self.world.pause()
        self.suspend()

    def resume(self):
        if self.mirror is not None:
            # 发送端使用同一主机的 monotonic_ns，丢弃暂停期间缓存的旧 UDP 帧。
            self.mirror.seq = time.monotonic_ns()
        if self.driver is not None:
            self.driver.commands(True)
        if not self.world.is_playing():
            self.world.play()
        self.active = True

    def zero_odom(self):
        for frame in self.frames.values():
            frame.origin = None
            frame.prev = None

    def power_on(self, reset_odom):
        if reset_odom:
            self.zero_odom()
        if self.sensors is not None:
            self.sensors.reset_history()

    def power_off(self):
        if self.active:
            self.suspend()

    def snapshot(self):
        bodies = {}
        for kind in self.home:
            view = self._view(kind)
            positions, orientations = view.get_world_poses()
            q = orientations[0].tolist()
            bodies[kind] = {
                'pose': [*positions[0].tolist(), *q[1:], q[0]],
                'velocity': view.get_velocities()[0].tolist(),
                'joints': list(view.dof_names),
                'positions': view.get_joint_positions()[0].tolist(),
                'velocities': view.get_joint_velocities()[0].tolist(),
            }
        origins = {}
        for kind, frame in self.frames.items():
            if frame.origin is not None:
                xyz, q = frame.origin
                origins[kind] = [*xyz, *q[1:], q[0]]
        data = dict(bodies=bodies, origins=origins)
        self.validate_restore(data)
        return data

    def validate_restore(self, payload):
        if (not isinstance(payload, dict) or set(payload) != {'bodies', 'origins'} or
                not isinstance(payload['bodies'], dict) or set(payload['bodies']) != set(self.home) or
                not isinstance(payload['origins'], dict) or not payload['origins'].keys() <= self.home.keys()):
            raise ValueError('Isaac 快照车型或结构不一致')
        for origin in payload['origins'].values():
            _pose(origin)
        for kind, state in payload['bodies'].items():
            names = list(self._view(kind).dof_names)
            if (not isinstance(state, dict) or state.get('joints') != names or
                    set(state) != {'pose', 'velocity', 'joints', 'positions', 'velocities'}):
                raise ValueError('Isaac 关节顺序或数量不匹配 ' + kind)
            _pose(state['pose'])
            _vector(state['velocity'], 6)
            _vector(state['positions'], len(names))
            _vector(state['velocities'], len(names))

    def restore(self, payload):
        # 先完整验证联合场景，避免第二个模型的错误造成仅第一辆车复位。
        self.validate_restore(payload)
        for kind, state in payload['bodies'].items():
            view = self._view(kind)
            x,y,z,i,j,k,w = _pose(state['pose'])
            view.set_world_poses(_batch((x,y,z)), _batch((w,i,j,k)))
            view.set_joint_positions(_batch(state['positions']))
            view.set_joint_velocities(_batch(state['velocities']))
            view.set_velocities(_batch(state['velocity']))
        if self.driver is not None:
            self.driver.hold()
            if hasattr(self.driver, 'latch_positions'):
                record = payload['bodies'][self.driver.kind]
                self.driver.latch_positions(dict(zip(record['joints'], record['positions'], strict=True)))
        self.zero_odom()
        for kind, pose in payload['origins'].items():
            if kind in self.frames:
                x,y,z,i,j,k,w = _pose(pose)
                self.frames[kind].origin = (x,y,z), (w,i,j,k)

    def reset(self):
        if self.mirror is not None:
            self.zero_odom()
            return '仅在下一帧归零 Isaac 镜像里程计，Gazebo 和 PX4 保持原状态'
        bodies = {}
        for kind, pose in self.home.items():
            names = list(self._view(kind).dof_names)
            bodies[kind] = dict(pose=pose, velocity=[0.]*6, joints=names,
                                positions=[0.]*len(names), velocities=[0.]*len(names))
        self.restore(dict(bodies=bodies, origins={}))

    def ready(self, running):
        """主循环在处理 ROS 回调、UDP、物理步进和发布消息前调用。"""
        if not running:
            if self.world.is_playing():
                self.world.pause()
            return False
        if not self.world.is_playing():
            if self.active:
                self.suspend()
            return False
        if not self.active:
            self.resume()
        return True
