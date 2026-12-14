#!/usr/bin/env python3
"""订阅双轮车车顶激光、前向毫米波雷达和前置深度相机。需要 ROS 2 环境。"""
import argparse
from pathlib import Path
import sys

if not __package__:
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main():
    if sys.argv[1:] in (["--help"], ["-h"]):
        argparse.ArgumentParser(description=__doc__).print_help()
        return
    from qinglan_rover.subscribe import main as subscribe
    subscribe()


if __name__ == '__main__':
    main()
