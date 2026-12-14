"""检查三份 ROS 手册中的具体启动命令。只解析参数，不执行文档中的 shell。"""
from contextlib import redirect_stderr, redirect_stdout
import io
from pathlib import Path
import re
import shlex
import unittest
from unittest.mock import patch

import ros1.classic
import run
import run_isaac


ROOT = Path(__file__).resolve().parents[1]
LAUNCH = re.compile(
    r'^(?:python3(?: -B)?|"\$(?:ISAAC|\{ISAAC\})/python\.sh")\s+(run(?:_isaac)?\.py)\s+(.+)$'
)


def examples(source):
    """提取 shell 独立行及 Markdown 行内代码，保留引号和源文件行号。"""
    lines = iter(enumerate(source.splitlines(), 1))
    for number, line in lines:
        while line.endswith("\\"):
            line = line[:-1] + " " + next(lines, (None, ""))[1].lstrip()
        for raw in [line, *re.findall(r"`([^`]+)`", line)]:
            match = LAUNCH.match(raw.strip())
            if match:
                yield number, match[1], shlex.split(match[2], comments=True)


class RosExamples(unittest.TestCase):
    def check_launch(self, args, _folder):
        # Gazebo 的入口在 launch 内才检查地图。这里验证文中的内置短名。
        if args.world and args.world.isidentifier():
            self.assertTrue((ROOT / "worlds" / (args.world + ".sdf")).is_file(), args.world)
        return 0

    def test_manual_commands(self):
        with patch.object(run, "launch", self.check_launch), \
             patch.object(ros1.classic, "launch", self.check_launch):
            self.check_manuals()

    def check_manuals(self):
        for name in ("ROS1.md", "ROS2.md", "ROS_DEVELOPMENT.md"):
            source = (ROOT / "docs" / name).read_text(encoding="utf8")
            commands = list(examples(source))
            self.assertTrue(commands, f"{name} 未提取到启动示例")
            for number, script, args in commands:
                with self.subTest(file=name, line=number, command=[script, *args]):
                    log = io.StringIO()
                    with redirect_stderr(log), redirect_stdout(log):
                        try:
                            if script == "run_isaac.py":
                                run_isaac.options(args)
                            else:
                                self.assertEqual(run.main(args), 0)
                        except SystemExit as exc:
                            if exc.code:
                                self.fail(log.getvalue())
