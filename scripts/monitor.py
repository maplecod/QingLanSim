#!/usr/bin/env python3
from pathlib import Path
import sys

if not __package__:
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from qinglan_rover.monitor import main

if __name__ == "__main__":
    raise SystemExit(main())
