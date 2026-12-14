#!/usr/bin/env python3
"""Gazebo Harmonic → 本机 Isaac Sim 的只读飞行姿态镜像。

在与 Gazebo 相同的 GZ_PARTITION 中启动系统 Python，选择 quad 或 plane。
    python3 isaac/flight_link.py plane
Isaac 主循环中先 mirror.tick()，再绘制并按返回的仿真时间发布传感器数据。
飞行器始终由 Gazebo/PX4 更新，控制指令不经过此链路。两端须载入同一地图。
参考 https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1PosePublisher.html
     https://gazebosim.org/api/transport/13/python.html
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import socket
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PORT = 19460
LOCAL = "127.0.0.1"
PROTOCOL = "qinglan.pose/1"
KINDS = ("quad", "plane")


def model_names(kind):
    """只同步该模型及属于它的直接子 link，拒绝来自数据包的任意 USD 路径。"""
    if kind not in KINDS:
        raise ValueError("飞行器类型须为 quad 或 plane")
    key = "ql_" + kind
    m = ET.parse(ROOT / "models" / key / "model.sdf").find("model")
    if m is None or m.get("name") != key:
        raise ValueError(f"模型 {key} 与 SDF 不一致")
    return (key, *(link.attrib["name"] for link in m.findall("link")))


def checked_pose(values):
    """仿真坐标为米制 ENU，四元数按 XYZW 传输。"""
    if not isinstance(values, (tuple, list)) or len(values) != 7:
        raise ValueError("位姿长度不符")
    if any(type(v) not in (float, int) or not math.isfinite(v) for v in values):
        raise ValueError("位姿数值无效")
    norm = math.hypot(*values[3:])
    if not .99 <= norm <= 1.01:
        raise ValueError("无效的位姿四元数")
    return (*values[:3], *(q/norm for q in values[3:]))


def _time_ns(header):
    stamp = header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nsec < 10**9:
        raise ValueError("仿真时间戳无效")
    return stamp.sec*10**9 + stamp.nsec


def pose_frame(msg, names):
    """读取模型专属 PosePublisher 的 Pose_V。姿态相对 frame_id，时间在每个子消息中。"""
    model = names[0]
    values = {}
    stamp = None
    for p in msg.pose:
        tags = {item.key: item.value[0] for item in p.header.data if item.value}
        child = tags.get("child_frame_id") or p.name
        path = child.replace("::", "/").strip("/").split("/")
        parent = tags.get("frame_id", "").replace("::", "/").strip("/").split("/")[-1]
        key = path[-1]
        if key == model:
            if parent in names or (len(path) > 1 and parent and path[-2] != parent):
                raise ValueError("只支持直接位于世界下的飞行器")
        elif key in names:
            # 同名 base_link 可能属于其它模型，不能仅按末级名称匹配。
            if len(path) > 1 and path[-2] != model:
                continue
            if parent != model and (parent or len(path) < 2):
                continue
        else:
            continue
        if key in values:
            raise ValueError(f"重复位姿 {key}")
        t = _time_ns(p.header)
        if stamp is not None and stamp != t:
            raise ValueError("拒绝不同仿真时刻的混合帧")
        stamp = t
        v, q = p.position, p.orientation
        values[key] = checked_pose((v.x, v.y, v.z, q.x, q.y, q.z, q.w))
    if len(values) != len(names):
        raise ValueError("位姿不完整，缺少 " + ", ".join(k for k in names if k not in values))
    return stamp, values


def packet(msg, names):
    stamp, values = pose_frame(msg, names)
    # 同一主机的单调时钟只用于消除 UDP 乱序，输出时间仍取 Gazebo 仿真时钟。
    return json.dumps([PROTOCOL, names[0], time.monotonic_ns(), stamp, values],
                      allow_nan=False, separators=(",", ":")).encode("utf-8")


def decode(data, names):
    record = json.loads(data)
    if not isinstance(record, list) or len(record) != 5:
        raise ValueError("未知飞行数据包")
    schema, model, seq, stamp, values = record
    if (schema, model) != (PROTOCOL, names[0]):
        raise ValueError("协议或机型不符")
    if not all(type(v) is int and 0 <= v < 2**63 for v in (stamp, seq)):
        raise ValueError("时间戳无效")
    if not isinstance(values, dict) or values.keys() != set(names):
        raise ValueError("姿态帧中的部件与本地 SDF 不匹配")
    return seq, stamp, {k: checked_pose(values[k]) for k in names}


def send(kind, port=PORT, topic=None):
    """由 Ubuntu 系统 Python 调用，本进程不需要 Isaac Sim 的 Python 环境。"""
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    names = model_names(kind)
    topic = topic or f"/model/{names[0]}/pose"
    node = Node()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sent = 0
        last_report = 0.

        def on_pose(msg):
            nonlocal sent, last_report
            try:
                sock.sendto(packet(msg, names), (LOCAL, port))
                sent += 1
                if sent == 1:
                    print(f"已收到 {names[0]} 及 {len(names)-1} 个部件的完整姿态", flush=True)
            except (OSError, ValueError, OverflowError) as exc:
                if time.monotonic()-last_report > 3:
                    last_report = time.monotonic()
                    print(f"镜像跳过一帧，{exc}", file=sys.stderr)

        if not node.subscribe(Pose_V, topic, on_pose):
            raise RuntimeError(f"无法订阅 {topic}")
        print(f"{topic} → {LOCAL}:{port}，Ctrl+C 结束", flush=True)
        try:
            while True:
                previous = sent
                time.sleep(5)
                if previous == sent:
                    print(f"未收到新姿态。检查暂停状态、模型 PosePublisher、GZ_PARTITION 和 gz topic -i -t {topic}",
                          file=sys.stderr, flush=True)
        finally:
            if hasattr(node, "unsubscribe"):
                node.unsubscribe(topic)


class Mirror:
    """Isaac 端。打开 USD 场景后、首次 World.reset 前构造，结束时 close()。"""

    def __init__(self, stage, kind, port=PORT):
        from pxr import Gf, Usd, UsdGeom, UsdPhysics

        self.stage, self.Usd, self.Gf = stage, Usd, Gf
        self.names = model_names(kind)
        self.seq = -1
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ops = {}
        try:
            self.sock.bind((LOCAL, port))
            self.sock.setblocking(False)
            path = "/World/" + self.names[0]
            prims = {key: stage.GetPrimAtPath(path if i == 0 else path + "/" + key)
                     for i, key in enumerate(self.names)}
            missing = [k for k, p in prims.items() if not p or not p.IsActive()]
            if missing:
                raise RuntimeError(f"{path} 缺少 {'、'.join(missing)}，请加载对应机型场景")
            root = prims[self.names[0]]
            if root.IsInstance():
                raise RuntimeError("镜像要求可编辑的飞行器子树，不能使用 instanceable 模型")
            # 只修改 session layer。禁用本机飞机的物理、接触、关节，保留静态地图和相机。
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                joints = stage.GetPrimAtPath(path + "/Joints")
                if joints:
                    joints.SetActive(False)
                for prim in Usd.PrimRange(root):
                    if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                        prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(False)
                    if prim.HasAPI(UsdPhysics.CollisionAPI):
                        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
                for name, prim in prims.items():
                    xf = UsdGeom.Xformable(prim)
                    original = xf.GetLocalTransformation()
                    op = xf.MakeMatrixXform()
                    op.Set(original)
                    self.ops[name] = op
        except Exception:
            self.close()
            raise

    def _apply(self, values):
        # 模型根写 ENU 世界位姿，所有 link 直接写相对模型的姿态。
        # 关节链已经由 Gazebo 求解，不能再叠加一次偏航和俯仰。
        Gf = self.Gf
        with self.Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for name, op in self.ops.items():
                x,y,z,qx,qy,qz,qw = values[name]
                mat = Gf.Matrix4d(1.)
                mat.SetRotate(Gf.Quatd(qw, qx, qy, qz))
                mat.SetTranslateOnly(Gf.Vec3d(x,y,z))
                op.Set(mat)

    def tick(self):
        """应用最新完整帧，返回仿真秒数。无新帧时保持画面并返回 None。"""
        latest = None
        for _ in range(256):
            try:
                data = self.sock.recv(65535)
            except BlockingIOError:
                break
            try:
                seq, stamp, values = decode(data, self.names)
            except (ValueError, TypeError, OverflowError, RecursionError):
                continue
            if seq > self.seq:
                self.seq = seq
                latest = stamp, values
        if latest is None:
            return None
        stamp, values = latest
        self._apply(values)
        return stamp*1e-9

    def close(self):
        self.sock.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("kind", choices=KINDS)
    parser.add_argument("--port", default=PORT, type=int, help="本机 UDP 接收端口，须与 Isaac 端一致")
    parser.add_argument("--topic", help="自定义模型 PosePublisher 的 Pose_V 话题")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("端口应在 1 到 65535 之间")
    try:
        send(args.kind, args.port, args.topic)
    except ImportError as err:
        parser.error(f"请使用 Gazebo 的系统 Python，检查 python3-gz-transport13 和 python3-gz-msgs10。{err}")
    except (OSError, ValueError, RuntimeError) as err:
        parser.error(str(err))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
