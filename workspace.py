#!/usr/bin/env python3
"""青岚工作空间。离线重建、比对和回归测试无需启动仿真器。"""
import argparse
import base64
import gzip
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import zlib

ROOT = Path(__file__).resolve().parent
# 这里只列构建输入。bench 是手工定义的标定场，其余世界从地形源码重建。
INPUTS = (
    "*.py", "*.md", "fleet/*.py", "qinglan_frames/*.py", "qinglan_io/*.py", "qinglan_rover/*.py", "isaac/*.py",
    "terrain/*.py", "terrain/*.template", "terrain/base/*.py", "terrain/base/*.template",
    "tools/*.py", "tools/*.template", "tests/*.py", "config/*.toml", "config/px4_io.json", "config/motion_test.sdf",
    "worlds/bench.sdf", "ros2/launch/*.py", "package.xml", "setup.cfg", "ros2/resource/*",
    "docs/*.md", "docs/images/*.jpg", "docs/images/Pad_Render.png", "青岚仿真指南.html",
    "ros1/*.py", "ros1/*.sh", "ros1/*.xml", "ros1/CMakeLists.txt", "ros1/src/*.cpp",
    "ros1/scripts/*", "ros1/launch/*.launch", "ros1/*.rviz",
    "scripts/*.py", "scripts/*.sh", "scripts/*.cmd",
    ".gitignore", ".gitattributes",
)


def run(folder, *args, quiet=False):
    # 不让本机挂载的地图替代当前工作空间的地图。
    env = dict(os.environ, PYTHONUTF8="1", PYTHONDONTWRITEBYTECODE="1")
    env.pop("QINGLAN_WORLDS_DIR", None)
    cmd = [sys.executable, "-B", *args]
    result = subprocess.run(cmd, cwd=folder, env=env, capture_output=quiet)
    if result.returncode:
        if quiet:
            print((result.stdout + result.stderr).decode("utf-8", "replace"), file=sys.stderr)
        raise SystemExit(f"{folder.name} 执行失败  {' '.join(args[:2])}")


def test(root):
    print("测试八款模型、共享地图及双平台接口", flush=True)
    run(root, "-m", "unittest", "discover", "-s", "tests")


def regenerate(stage, gazebo_only=False, preview=True):
    sources = set()
    for pattern in INPUTS:
        for file in ROOT.glob(pattern):
            if file.is_file():
                rel = file.relative_to(ROOT)
                (stage / rel.parent).mkdir(exist_ok=True, parents=True)
                shutil.copyfile(file, stage / rel)
                sources.add(rel)
    print("1/2  从城市和地形源码生成全图、分区、路线与栅格", flush=True)
    run(stage, "terrain/base/build.py", "--output", str(stage), quiet=True)
    print("2/2  统一装配八款模型和仿真场景", flush=True)
    run(stage, "-c", f"from scripts.rebuild import export_assets; export_assets({gazebo_only}, {preview})", quiet=True)
    # 构建时只重写手工指南的内嵌配置区，也纳入生成物比对。
    if preview:
        sources.remove(Path("青岚仿真指南.html"))
    return sorted({p.relative_to(stage) for p in stage.rglob("*") if p.is_file()} - sources)


def unpack_html(data):
    # gzip 标头、压缩级别及 zlib 版本可能随平台变化，按解压后的几何比较。
    def unpack(match):
        return gzip.decompress(base64.b64decode(match[0], validate=True))
    return re.sub(rb"H4sI[A-Za-z0-9+/=]{1024,}", unpack, data)


def same_file(a, b):
    if not b.is_file():
        return False
    x, y = a.read_bytes(), b.read_bytes()
    if x == y:
        return True
    if a.suffix in {".stl", ".png"}:
        return False
    x, y = x.replace(b"\r\n", b"\n"), y.replace(b"\r\n", b"\n")
    if a.suffix == ".html" and x != y:
        try:
            return unpack_html(x) == unpack_html(y)
        except (ValueError, OSError, EOFError, zlib.error):
            return False
    return x == y


def retire_tiles(extras):
    """只归档旧清单确认的 USD 地块，保留自定义文件。"""
    manifest = ROOT / "isaac/manifest.json"
    if not extras or not manifest.is_file():
        return
    old = json.loads(manifest.read_text(encoding="utf8"))["assets"]
    tiles = Path("isaac/assets/map")
    if not all(p.parent == tiles and p.name in old
               and re.fullmatch(r"[\w]+_[0-9a-f]{12}\.usda", p.name)
               and (ROOT / p).resolve() == ROOT / p for p in extras):
        return
    archive = ROOT / "archive"
    if archive.resolve() != archive:
        raise SystemExit("archive 不能指向其他目录。")
    archive.mkdir(exist_ok=True)
    dest = Path(tempfile.mkdtemp(prefix="usd_tiles_", dir=archive))
    for rel in extras:
        (ROOT / rel).rename(dest / rel.name)
    print(f"已将 {len(extras)} 个旧清单地块移至 {dest.relative_to(ROOT)}")
    extras.clear()


def sync(stage, outputs, update, gazebo_only=False):
    changed = [p for p in outputs if not same_file(stage / p, ROOT / p)]
    # 旧版 USD 地块文件名会随模型摘要变化。清单外的自建资产仅提示。
    dirs = ("worlds",) if gazebo_only else ("worlds", "isaac/stages", "isaac/assets")
    extras = sorted(p.relative_to(ROOT) for d in dirs for p in (ROOT / d).rglob("*")
                    if p.suffix in {".sdf", ".dae", ".stl", ".usda"}
                    and p.relative_to(ROOT) not in outputs and p != ROOT / "worlds/bench.sdf")
    if update:
        retire_tiles(extras)
    for p in extras:
        print("生成清单外的资产，请核对", p.as_posix())
    if extras:
        raise SystemExit("请核对清单外资产，保留为自定义场景时可将其移入独立目录。")
    if update:
        for rel in changed:
            dest = ROOT / rel
            if not dest.resolve().is_relative_to(ROOT) or dest.is_symlink():
                raise SystemExit(f"拒绝写入链接或工作空间以外的路径 {rel}")
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(stage / rel, dest)
            print("已更新", rel.as_posix())
        changed = [p for p in changed if not same_file(stage / p, ROOT / p)]
    if changed:
        for rel in changed:
            print("过期或缺失", rel.as_posix())
        raise SystemExit("请核对源文件及手工改动，再执行 workspace.py build。")
    print(f"已比对 {len(outputs)} 份生成文件，均与当前源码一致。", flush=True)


def refresh(update, gazebo_only=False, preview=True):
    with tempfile.TemporaryDirectory(prefix="qinglan-") as tmp:
        stage = Path(tmp)
        outputs = regenerate(stage, gazebo_only, preview)
        if update and not gazebo_only:
            test(stage)
        sync(stage, outputs, update, gazebo_only)
        if not update:
            test(ROOT)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("check", "build", "test"), nargs="?", default="check",
                        help="check 隔离重建并核对，build 测试通过后更新生成物，test 只执行回归测试")
    args = parser.parse_args()
    if sys.version_info < (3, 11):
        parser.error("请使用 Python 3.11 或更高版本。")
    if args.action == "test":
        test(ROOT)
        return
    refresh(args.action == "build")


if __name__ == "__main__":
    main()
