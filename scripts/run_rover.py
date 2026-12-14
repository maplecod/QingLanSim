#!/usr/bin/env python3
"""兼容旧版差速车命令，所有选项转给统一入口。"""
from pathlib import Path
import sys

if not __package__:
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from run import main

if __name__ == "__main__":
    raise SystemExit(main(["rover", *sys.argv[1:]]))
