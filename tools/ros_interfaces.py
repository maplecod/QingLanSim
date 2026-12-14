#!/usr/bin/env python3
"""按载具及 TOML 导出 ROS 1 / ROS 2 接口清单。离线运行，不会连接或启动 ROS。"""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(ROOT))
    sys.dont_write_bytecode = True

from qinglan_io.channels import aircraft, pad_results
from fleet.profiles import NEW, load
from qinglan_io.compat import manifest


def ports_for(kind, config=None, pad=False):
    if kind in ("quad", "plane"):
        if config is not None:
            raise ValueError("--config 仅用于地面平台")
        ports = aircraft(kind)
    elif kind in NEW:
        from fleet.bridge import channels
        ports = channels(load(kind, config), kind)
    elif kind in ("rover", "car"):
        if kind == "rover":
            from qinglan_rover.build import channels
            from qinglan_rover.configure import load_config
        else:
            from fleet.bridge import channels
            from fleet.sensors import load_config
        ports = channels(load_config(config or ROOT / "config" / (kind + ".toml")))
    else:
        raise ValueError("不支持的载具 " + kind)
    if pad:
        if kind != "quad":
            raise ValueError("--pad 仅适用于启用识别器的四旋翼")
        ports.extend(pad_results())
    return ports


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("rover", "car", "quad", "plane", *NEW))
    parser.add_argument("--config", type=Path, help="与仿真一致的地面平台 TOML")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--sensors", action="store_true", help="列出所有公开感知话题")
    selection.add_argument("--topic", action="append", default=[], help="只增加指定感知话题，可重复")
    parser.add_argument("--control", action="store_true", help="加入车速、机器人关节或固定翼云台输入，不含飞控")
    parser.add_argument("--pad", action="store_true", help="加入四旋翼降落板识别器的输出")
    parser.add_argument("--json", action="store_true", help="输出 JSON 接口清单，不能直接用作桥配置")
    opts = parser.parse_args(argv)
    try:
        rows = manifest(ports_for(opts.kind, opts.config, opts.pad), sensors=opts.sensors,
                        only=opts.topic, control=opts.control)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    if opts.json:
        print(json.dumps(rows, ensure_ascii=False, indent=2))
    else:
        print("离线接口清单，仅描述期望方向。未启动桥接。")
        print("方向\t话题\tROS 1 类型\tROS 2 类型\t已知坐标系")
        for row in rows:
            print(row["direction"], row["topic"], row["ros1_type"], row["ros2_type"],
                  row["frame_id"] or "-", sep="\t")


if __name__ == "__main__":
    main()
