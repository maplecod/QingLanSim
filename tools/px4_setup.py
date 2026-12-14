#!/usr/bin/env python3
"""仅按需在独立目录准备 Linux PX4 SITL 与 ROS 2 接口。默认只打印计划。"""
import argparse
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile


PROJECT = Path(__file__).resolve().parents[1]
REPOS = {
    "px4": "https://github.com/PX4/PX4-Autopilot.git",
    "agent": "https://github.com/eProsima/Micro-XRCE-DDS-Agent.git",
    "msgs": "https://github.com/PX4/px4_msgs.git",
}
AGENTS = {"humble": "v2.4.2", "jazzy": "v2.4.3"}
PX4_TAG = "v1.16.2"
HEADER = "# Qinglan PX4 setup v1 "


def options(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--install", action="store_true", help="拉取缺失的组件并构建，生成 setup.bash")
    parser.add_argument("--ros-distro", choices=AGENTS,
                        help="默认取 ROS_DISTRO，未加载 ROS 时用 jazzy")
    parser.add_argument("--components", nargs="+", choices=REPOS, default=list(REPOS),
                        help="可指定一个或多个组件，默认全部")
    parser.add_argument("--root", type=Path, default=Path.home()/".local/share/qinglan/px4",
                        help="独立安装根目录，按 ROS 发行版隔离")
    parser.add_argument("--px4", type=Path, help="复用已构建的 PX4 源码根目录，优先于 PX4_HOME")
    parser.add_argument("--agent-prefix", type=Path, help="复用已核对版本的 Agent 安装前缀，包含 bin/")
    parser.add_argument("--msgs-prefix", type=Path, help="复用已核对版本的 px4_msgs colcon 安装前缀")
    args = parser.parse_args(argv)
    args.ros_distro = args.ros_distro or os.environ.get("ROS_DISTRO") or "jazzy"
    if args.ros_distro not in AGENTS:
        parser.error("请选择 ROS 2 humble 或 jazzy，不要混用 ROS 环境")
    return args


def ready(name, prefix):
    if name == "msgs":
        # colcon 的合并布局与默认隔离布局都从工作区 install/local_setup.bash 加载。
        return ((prefix/"local_setup.bash").is_file() and
                any((folder/"share/px4_msgs/package.xml").is_file()
                    for folder in (prefix, prefix/"px4_msgs")))
    exe = prefix/("bin/MicroXRCEAgent" if name == "agent" else "build/px4_sitl_default/bin/px4")
    return exe.is_file() and os.access(exe, os.X_OK)


def environment(distro, prefixes):
    # 只记录安装路径，使分次选择组件时可以保留此前成功的设置。
    lines = [HEADER + json.dumps(prefixes, sort_keys=True)]
    if "agent" in prefixes or "msgs" in prefixes:
        lines += [
            'if [ -z "${ROS_DISTRO:-}" ]; then',
            f'  source /opt/ros/{distro}/setup.bash || return 1',
            'fi',
            f'if [ "$ROS_DISTRO" != "{distro}" ]; then echo "请使用 ROS 2 {distro}" >&2; return 1; fi',
        ]
    if "px4" in prefixes:
        lines.append("export PX4_HOME=" + shlex.quote(prefixes["px4"]))
    if "agent" in prefixes:
        lines += [
            "export PX4_AGENT_PREFIX=" + shlex.quote(prefixes["agent"]),
            'if [ -f "$PX4_AGENT_PREFIX/local_setup.bash" ]; then',
            '  source "$PX4_AGENT_PREFIX/local_setup.bash" || return 1',
            'fi',
            'export PATH="$PX4_AGENT_PREFIX/bin:$PATH"',
        ]
    if "msgs" in prefixes:
        lines += ["export PX4_MSGS_PREFIX=" + shlex.quote(prefixes["msgs"]),
                  'source "$PX4_MSGS_PREFIX/local_setup.bash" || return 1']
    return "\n".join(lines) + "\n"


def read_setup(path, distro):
    if path.is_symlink():
        raise ValueError(f"拒绝覆盖符号链接 {path}")
    if not path.exists():
        return {}
    data = path.read_text(encoding="utf-8")
    if data.startswith(HEADER):
        prefixes = json.loads(data.splitlines()[0][len(HEADER):])
        if isinstance(prefixes, dict) and data == environment(distro, prefixes):
            return prefixes
    raise ValueError(f"已有非本工具生成或人工改动的 {path}，请另选 --root")


def write_setup(path, distro, prefixes):
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, encoding="utf-8",
                                     newline="\n", delete=False) as f:
        f.write(environment(distro, prefixes))
    Path(f.name).replace(path)


def component(args, base, name, previous):
    tag = AGENTS[args.ros_distro] if name == "agent" else PX4_TAG
    work = base/f"{name}-{tag}"
    source = work/"src"
    managed = source if name == "px4" else work/"install"
    external = {"px4": args.px4 or os.environ.get("PX4_HOME"),
                "agent": args.agent_prefix, "msgs": args.msgs_prefix}[name]
    if not external and name in previous and ready(name, Path(previous[name])):
        external = previous[name]
    if not external and name == "px4" and ready(name, Path.home()/"PX4-Autopilot"):
        external = Path.home()/"PX4-Autopilot"
    if external:
        prefix = Path(external).expanduser().resolve()
        if not ready(name, prefix):
            raise ValueError(f"{name} 复用目录缺少构建产物 {prefix}。请核对参数或取消 PX4_HOME 后另行安装。")
        print(f"[{name}] 复用 {prefix}，请确认与 {tag} 兼容")
        return prefix, []
    if work.is_symlink() or source.is_symlink() or (work/"install").is_symlink():
        raise ValueError(f"不在符号链接中构建 {work}")
    owner = work/".qinglan-source"
    commands = []
    if work.exists():
        # 只续建本工具自己下载、版本未变且无跟踪文件改动的源码。
        if not owner.is_file() or not (source/".git").is_dir():
            raise ValueError(f"已有未确认的目录 {work}，不在其中构建。请另选 --root")
        if ready(name, managed) and (work/".complete").is_file():
            print(f"[{name}] 复用 {managed}")
            return managed, []
    else:
        clone = ["git", "clone", "--branch", tag, "--single-branch"]
        if name == "px4":
            clone.append("--recursive")
        commands.append((work, clone + [REPOS[name], "src"]))
    if name == "px4":
        commands.append((source, ["make", "px4_sitl"]))
    else:
        commands.append((work, ["colcon", "build", "--merge-install", "--base-paths", "src"]))
    print(f"[{name}] {tag} → {managed}")
    for cwd, cmd in commands:
        print(f"  (cd {shlex.quote(str(cwd))} && {shlex.join(cmd)})")
    return managed, commands


def build(name, prefix, commands):
    work = prefix.parent
    source = work/"src"
    owner = work/".qinglan-source"

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=source, text=True).strip()

    if commands[0][1][:2] == ["git", "clone"]:
        work.mkdir()
        cwd, cmd = commands[0]
        subprocess.run(cmd, cwd=cwd, check=True)
        owner.write_text(git("rev-parse", "HEAD"), encoding="utf-8")
    elif (git("rev-parse", "HEAD") != owner.read_text(encoding="utf-8")
          or git("status", "--porcelain", "--untracked-files=no")):
        raise ValueError(f"{source} 源码已变化，拒绝续建，请另选 --root")
    cwd, cmd = commands[-1]
    subprocess.run(cmd, cwd=cwd, check=True)
    if not ready(name, prefix) or (name == "agent" and not (prefix/"local_setup.bash").is_file()):
        raise RuntimeError(f"{name} 构建结束但缺少预期产物，请核对 {prefix}")
    (work/".complete").touch()


def setup(args):
    distro = args.ros_distro
    base = (args.root.expanduser()/distro).resolve()
    if PROJECT == base or PROJECT in base.parents:
        raise ValueError("--root 必须位于当前工程之外")
    path = base/"setup.bash"
    previous = read_setup(path, distro)
    plans = {name: component(args, base, name, previous) for name in dict.fromkeys(args.components)}
    pending = {name for name, (_, cmds) in plans.items() if cmds}
    problems = []
    if pending:
        tools = {"git", "cmake"}
        if "px4" in pending:
            tools.update(("make", "ninja", "gz"))
        if pending & {"agent", "msgs"}:
            tools.add("colcon")
            if os.environ.get("ROS_DISTRO") != distro:
                problems.append(f"请先在干净终端 source /opt/ros/{distro}/setup.bash")
        missing = sorted(t for t in tools if not shutil.which(t))
        if missing:
            problems.append("缺少命令 " + ", ".join(missing))
    print(f"安装后在 Bash 中执行 source {shlex.quote(str(path))}")
    if not args.install:
        for issue in problems:
            print("提示：" + issue)
        print("仅预览。添加 --install 才会写入或构建。")
        return
    if not sys.platform.startswith("linux"):
        raise RuntimeError("安装仅支持 Linux。")
    if problems:
        raise RuntimeError("；".join(problems))
    base.mkdir(parents=True, exist_ok=True)
    for name, (prefix, commands) in plans.items():
        if commands:
            build(name, prefix, commands)
        if name == "px4" and not (prefix/"build/px4_sitl_default/bin/px4-gz_bridge").is_file():
            print("提示：未找到 px4-gz_bridge 模块链接。请确认构建时已安装 Gazebo Harmonic 开发库。")
        previous[name] = str(prefix)
        write_setup(path, distro, previous)
        print(f"[{name}] 已就绪 {prefix}")


def main(argv=None):
    try:
        setup(options(argv))
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"准备失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
