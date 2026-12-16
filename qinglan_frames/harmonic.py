"""只控制本次 Gazebo Harmonic 仿真。所有请求使用启动器传下来的 Transport 环境。"""
import math
import re
import subprocess
import time

from qinglan_io import channels
from qinglan_io.ros2_gz import GZ_TYPES
from .geometry import checked_pose


def _name(value):
    # 服务路径只允许单个世界名。模型名还要嵌入 protobuf 的字符串字段。
    if not isinstance(value, str) or not re.fullmatch(r"[\w.-]+", value) or value in (".", ".."):
        raise ValueError("Gazebo 世界或模型名无效")
    return value


def _sim_times(text):
    """读取 WorldStatistics 中的仿真时间，忽略并行推进的 real_time。"""
    stamps = []
    for block in re.findall(r"\bsim_time\s*\{([^{}]*)\}", text):
        # protobuf 在零时刻可只输出 sim_time {}，整秒时也可省略 nsec。
        if re.sub(r"\b(?:sec|nsec)\s*:\s*\d+\b", "", block).strip():
            raise RuntimeError("Gazebo 仿真时间格式错误")
        values = dict(re.findall(r"\b(sec|nsec)\s*:\s*(\d+)", block))
        nanos = int(values.get("nsec", 0))
        if nanos >= 1_000_000_000:
            raise RuntimeError("Gazebo 仿真纳秒值超出范围")
        stamps.append(int(values.get("sec", 0)) * 1_000_000_000 + nanos)
    if len(stamps) < 2:
        raise RuntimeError("未读取到两帧 Gazebo 世界统计数据")
    return stamps[-2:]


class World:
    """本地世界暂停、继续、复位及静止位置恢复。所有超时的单位均为秒。"""

    def __init__(self, name, env, timeout=8.):
        self.name = _name(name)
        self.env = dict(env)
        if type(timeout) not in (float, int) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Gazebo 控制超时必须为正的有限值")
        self.timeout = timeout

    def _run(self, args, timeout):
        try:
            result = subprocess.run(
                ["gz", *args], env=self.env, stdin=subprocess.DEVNULL,
                capture_output=True, text=True, timeout=timeout, check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"等待 Gazebo {args[2]} 超时，请检查场景和 GZ_PARTITION") from exc
        except OSError as exc:
            raise RuntimeError(f"无法调用 Gazebo gz 命令：{exc}") from exc
        # 某些 gz topic 版本遇到发布错误只在诊断流中说明原因。
        if result.returncode or re.search(r"(?im)\[err\]|^\s*error\b", result.stderr):
            detail = (result.stderr.strip() or result.stdout.strip())[:240]
            raise RuntimeError(f"Gazebo {args[2]} 失败，退出码 {result.returncode}。{detail}")
        return result

    def _service(self, endpoint, kind, request):
        path = f"/world/{self.name}/{endpoint}"
        result = self._run(["service", "-s", path, "--reqtype", "gz.msgs." + kind,
                            "--reptype", "gz.msgs.Boolean", "--timeout",
                            str(math.ceil(self.timeout * 1000)), "--req", request], self.timeout + 1.)
        # CLI 在服务超时或 false 响应时也可能返回 0，不能只检查退出码。
        if not re.fullmatch(r"\s*data\s*:\s*true\s*", result.stdout):
            reason = (result.stderr.strip() or result.stdout.strip() or "未收到肯定答复")[:240]
            raise RuntimeError(f"Gazebo 服务 {path} 未确认操作。{reason}")

    def _control(self, paused, reset=False):
        request = "pause: true" if paused else "pause: false"
        if reset:
            request += " reset { all: true }"
        self._service("control", "WorldControl", request)
        # 世界控制服务异步入队。确认仿真时钟静止、重新推进或确已回零后再操作模型。
        path = f"/world/{self.name}/stats"
        deadline = time.monotonic() + self.timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise RuntimeError(f"Gazebo {path} 未确认世界状态 {request}")
            stats = self._run(["topic", "-t", path, "-e", "-n", "2"], left).stdout
            before, after = _sim_times(stats)
            # 部分版本省略默认的 paused 字段。若有明确标志，时钟和标志都须一致。
            flags = re.findall(r"\bpaused\s*:\s*(true|false)\b", stats)
            if paused:
                if before == after and "false" not in flags and (not reset or after == 0):
                    return
            elif before < after and "true" not in flags:
                return
            time.sleep(.05)

    def pause(self):
        self._control(True)

    def resume(self):
        self._control(False)

    def reset(self):
        """复位整个世界及仿真时钟，保持暂停，控制器须显式调用 resume。"""
        self._control(True, reset=True)

    def set_pose(self, name, pose):
        """位姿为世界系 (x,y,z,qx,qy,qz,qw)。不通过位姿服务假设速度也会归零。"""
        x, y, z, qx, qy, qz, qw = checked_pose(pose)
        request = (f'name: "{_name(name)}" position {{ x: {x} y: {y} z: {z} }} '
                   f'orientation {{ x: {qx} y: {qy} z: {qz} w: {qw} }}')
        self._service("set_pose", "Pose", request)

    def brake(self, kind):
        """停止原 ROS 桥后直接清空仿真插件目标。即便一路失败，也尝试停止其余轮轴。"""
        if kind in ("quad", "plane", "humanoid", "quadruped"):
            return
        errors = []
        ports = channels.ground("car" if kind == "dock" else kind, {"sensors": []})
        for port in ports:
            if port.group != "actuator":
                continue
            msg = "gz.msgs." + GZ_TYPES[port.message]
            value = "linear { x: 0 } angular { z: 0 }" if port.message == channels.TWIST else "data: 0"
            try:
                self._run(["topic", "-t", port.gz_topic, "-m", msg, "-p", value], self.timeout)
            except RuntimeError as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError("Gazebo 清空车轮指令失败。" + " / ".join(errors))
