"""ROS 1 / Gazebo Classic 的本机仿真控制。导入本模块不依赖 Noetic。"""
import math
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import time
from urllib.parse import urlsplit
from uuid import uuid4
from xml.etree import ElementTree as ET

from fleet.assemble import xml
from qinglan_frames.geometry import checked_pose
from qinglan_frames.lifecycle import Session
from . import GROUND, WHEELED


def _local_master(uri):
    address = urlsplit(uri)
    hosts = {"localhost", "127.0.0.1", "::1", socket.gethostname().lower()}
    if address.scheme != "http" or address.hostname not in hosts:
        raise RuntimeError("Classic 生命周期仅支持本机 ROS_MASTER_URI")


def _require_free_server(master):
    """避免新 roslaunch 在同一 Master 中顶掉先前的 /gazebo。"""
    try:
        publishers, _, services = master.getSystemState()
    except ConnectionRefusedError:
        # 本机还没有 roscore，允许由本次 roslaunch 创建。
        return
    if (dict(publishers).get("/clock") or
            any(name in ("/gazebo/get_model_state", "/gazebo/pause_physics")
                and owners for name, owners in services)):
        raise RuntimeError("当前 ROS Master 已有仿真时钟或 Gazebo 服务，请先结束原仿真或使用独立本机 Master")


def _vector(values, n):
    if (not isinstance(values, (list, tuple)) or len(values) != n or
            not all(type(x) in (float, int) and math.isfinite(x) for x in values)):
        raise ValueError("位姿、速度或关节数据无效")
    return list(values)


def _pose(msg):
    p, q = msg.position, msg.orientation
    return list(checked_pose((p.x, p.y, p.z, q.x, q.y, q.z, q.w)))


def _set_pose(msg, value):
    p, q = msg.position, msg.orientation
    p.x, p.y, p.z, q.x, q.y, q.z, q.w = checked_pose(value)


def _stop(proc):
    if proc is None or proc.poll() is not None:
        return
    # 只通知本次启动的 roslaunch，由其关闭登记的节点和独立的 gzserver。
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=25)
    except subprocess.TimeoutExpired:
        proc.terminate()
        proc.wait(timeout=5)


def _prepare(folder, path, ground):
    """在运行目录拆分启动文件，不改用户的地图和离线导出模板。"""
    world = ET.parse(str(folder / "sim.world"))
    models, joints = {}, {}
    for model in world.findall("world/model"):
        plugin = model.find("plugin[@filename='libqinglan_drive.so']")
        if plugin is None:
            continue
        k = plugin.findtext("kind")
        models[k] = model.get("name")
        ET.SubElement(plugin, "session_path").text = path
        if ground:
            ET.SubElement(plugin, "managed_power").text = "true"
        if k in GROUND:
            for j in model.findall("joint"):
                if j.get("type") not in ("revolute", "prismatic", "continuous"):
                    continue
                joints[j.get("name")] = (float(j.findtext("axis/limit/lower", "-inf")),
                                          float(j.findtext("axis/limit/upper", "inf")))
    if not models:
        raise RuntimeError("当前场景没有 Classic 动态载具")
    xml(folder / "managed.world", world.getroot())
    server = ET.parse(str(folder / "classic.launch")).getroot()
    launch = server.find("include")
    launch.find("arg[@name='world_name']").set("value", shlex.quote(str(folder / "managed.world")))
    if ground:
        launch.find("arg[@name='paused']").set("value", "true")
        devices = ET.Element("launch")
        for item in list(server):
            if item.tag == "env":
                devices.append(item)
            elif item.tag == "node" and item.get("pkg") == "qinglan_classic":
                devices.append(item)
                server.remove(item)
        xml(folder / "devices.launch", devices)
    xml(folder / "server.launch", server)
    return models, joints


class Classic:
    """地面模式暂停世界并独立重启设备。带飞行模型的场景整场重启。"""

    def __init__(self, args, folder):
        _local_master(os.getenv("ROS_MASTER_URI", "http://localhost:11311"))
        from gazebo_msgs import srv
        from gazebo_msgs.msg import ModelState
        from std_srvs.srv import Empty, SetBool
        import rosgraph
        import rospy

        self.ros = rospy
        self.master = rosgraph.Master("/qinglan_session")
        self.types = {
            "pause_physics": Empty, "unpause_physics": Empty, "reset_simulation": Empty,
            "get_model_state": srv.GetModelState, "set_model_state": srv.SetModelState,
            "get_joint_properties": srv.GetJointProperties,
            "set_model_configuration": srv.SetModelConfiguration,
            "get_origin": srv.GetModelState, "set_origin": srv.SetModelState,
            "enable_drive": SetBool, "power": SetBool, "get_physics_properties": srv.GetPhysicsProperties,
        }
        self.ModelState = ModelState
        self.kind = args.kind
        self.folder = Path(folder).resolve()
        self.ground = self.kind in GROUND
        self.timeout = args.timeout
        self.server = self.devices = None
        self.paused = True
        self.last_check = 0.

    def _launch(self, name):
        return subprocess.Popen(["roslaunch", str(self.folder / name)], start_new_session=True,
                                stdin=subprocess.DEVNULL,
                                env=dict(os.environ, QINGLAN_CLASSIC_SESSION=self.path))

    def _ready(self, proc, endpoint):
        from rosgraph.masterapi import MasterException
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError(f"Classic 进程退出，未就绪 {endpoint}")
            try:
                self.master.lookupService(endpoint)
            except (OSError, MasterException):
                time.sleep(.1)
                continue
            if not self.ros.core.is_initialized():
                self.ros.init_node("qinglan_session", anonymous=True, disable_signals=True,
                                   disable_rostime=True)
            self.ros.wait_for_service(endpoint, timeout=4.)
            return
        raise RuntimeError(f"Classic 未就绪 {endpoint}，请检查 ros1/build.sh 编译和 ROS 环境")

    def start_server(self):
        _require_free_server(self.master)
        # 每次都分配新的路径，用本次插件的服务核实 /gazebo 服务属于同一 gzserver。
        self.path = "/qinglan/session_" + uuid4().hex
        self.models, self.joints = _prepare(self.folder, self.path, self.ground)
        self.anchor = self.path + "/" + next(iter(self.models)) + "/get_origin"
        self.server = self._launch("server.launch")
        self._ready(self.server, self.anchor)
        self.paused = self.ground

    def _call(self, service, *values, kind=None):
        if self.server is None or self.server.poll() is not None:
            raise RuntimeError("本次 Gazebo 已停止")
        prefix = self.path + "/" + kind if kind else "/gazebo"
        if service == "enable_drive":
            prefix = self.path
        endpoint = prefix + "/" + service
        try:
            if service != "enable_drive":
                # 同个 roscpp 进程只使用一个 TCPROS 服务监听端口。
                if self.master.lookupService(endpoint) != self.master.lookupService(self.anchor):
                    raise RuntimeError("当前 Gazebo 与本次会话不匹配")
            result = self.ros.ServiceProxy(endpoint, self.types[service])(*values)
        except Exception as exc:
            raise RuntimeError(f"调用 Classic 服务 {endpoint} 失败，{exc}") from exc
        if not getattr(result, "success", True):
            raise RuntimeError(f"{endpoint} 拒绝请求，{getattr(result, 'status_message', '')}")
        return result

    def _gate(self, enabled):
        if self.kind == "dock" or (self.kind in WHEELED and self.devices is not None):
            self._call("enable_drive", enabled)

    def pause(self):
        if self.server is None:
            return
        self._gate(False)
        self._call("pause_physics")
        self.paused = True

    def resume(self):
        if self.paused:
            self._call("unpause_physics")
        self._gate(True)
        self.paused = False

    def power_on(self, reset_odom):
        if not self.ground:
            self.start_server()
        else:
            if reset_odom:
                self.zero_odom()
            self._call("power", True, kind=self.kind)
            self.devices = self._launch("devices.launch")
        if self.kind in WHEELED or self.kind == "dock":
            self._ready(self.devices or self.server, self.path + "/enable_drive")

    def power_off(self):
        if self.ground:
            self._call("power", False, kind=self.kind)
            _stop(self.devices)
            self.devices = None
        else:
            # Classic 的 MAVLink 插件和 SITL 需要重建时间与连接，绝不向外部飞控发指令。
            _stop(self.server)
            self.server = None

    def reset(self):
        if self.ground:
            self._call("reset_simulation")
        else:
            return "已重新载入初始场景和本次仿真节点"

    def zero_odom(self):
        for kind in self.models:
            self._call("set_origin", self.ModelState(), kind=kind)
        return "下一帧重建局部原点，飞行器仅改变仿真对照里程计"

    def snapshot(self):
        if not self.ground:
            raise RuntimeError("Classic 不支持飞行场景快照")
        running = not self.paused
        if running:
            self.pause()
        try:
            name = self.models[self.kind]
            state = self._call("get_model_state", name, "world")
            origin = self._call("get_origin", name, "world", kind=self.kind)
            joints = {}
            for key in self.joints:
                data = self._call("get_joint_properties", name + "::" + key)
                joints[key] = _vector(data.position, 1)[0]
            v, w = state.twist.linear, state.twist.angular
            payload = dict(model=name, pose=_pose(state.pose), velocity=[v.x, v.y, v.z, w.x, w.y, w.z],
                           origin=_pose(origin.pose) if origin.status_message == "ready" else None,
                           joints=joints)
            self.validate_restore(payload)
            return payload
        finally:
            if running:
                self.resume()

    def validate_restore(self, data):
        if not self.ground or not isinstance(data, dict) or data.get("model") != self.models[self.kind]:
            raise ValueError("快照模型与当前 Classic 车辆不符")
        if set(data) != {"model", "pose", "origin", "velocity", "joints"}:
            raise ValueError("Classic 快照字段不完整")
        checked_pose(_vector(data["pose"], 7))
        if data["origin"] is not None:
            checked_pose(_vector(data["origin"], 7))
        _vector(data["velocity"], 6)
        joints = data["joints"]
        if not isinstance(joints, dict) or set(joints) != set(self.joints):
            raise ValueError("Classic 快照关节集合不匹配")
        for key, (lo, hi) in self.joints.items():
            value = _vector([joints[key]], 1)[0]
            if not lo - .001 <= value <= hi + .001:
                raise ValueError(f"Classic 快照关节越界 {key}")

    def restore(self, data):
        self.validate_restore(data)
        self.reset()
        name = self.models[self.kind]
        if self.joints:
            self._call("set_model_configuration", name, "", list(self.joints),
                       [data["joints"][key] for key in self.joints])
        state = self.ModelState()
        state.model_name, state.reference_frame = name, "world"
        _set_pose(state.pose, data["pose"])
        v, w = state.twist.linear, state.twist.angular
        v.x, v.y, v.z, w.x, w.y, w.z = data["velocity"]
        self._call("set_model_state", state)
        origin = self.ModelState()
        if data["origin"] is not None:
            origin.reference_frame = "world"
            _set_pose(origin.pose, data["origin"])
        self._call("set_origin", origin, kind=self.kind)

    def alive(self):
        if self.server is not None:
            if self.server.poll() is not None:
                return False
            if self.devices is not None and self.devices.poll() is not None:
                raise RuntimeError("Classic 设备进程已退出")
            # 等待上电和暂停时，防止 GUI 的播放按钮意外恢复物理步。
            if self.paused and time.monotonic() - self.last_check > .25:
                self.last_check = time.monotonic()
                if not self._call("get_physics_properties").pause:
                    self._call("pause_physics")
        return True

    def close(self):
        try:
            _stop(self.devices)
        finally:
            _stop(self.server)


def run_managed(args, folder, data):
    members = [(k, row["local"]) for k, row in data["agents"].items()]
    adapter = Classic(args, folder)
    try:
        with Session(args, "classic", data["scene"], members) as session:
            if adapter.ground:
                adapter.start_server()
            session.start(adapter)
            while adapter.alive():
                session.poll()
                time.sleep(.04)
            return adapter.server.returncode
    except KeyboardInterrupt:
        return 130
    finally:
        adapter.close()
