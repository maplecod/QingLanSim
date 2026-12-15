"""离线核对工程文档与 ROS、PX4 入口的一致性，不执行文档中的 shell。"""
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
from tools import px4_io, px4_setup, ros_manual


ROOT = Path(__file__).resolve().parents[1]
MANUALS = [ROOT / "README.md", *sorted((ROOT / "docs").glob("*.md"))]
PX4_TOOL = re.compile(r'^(?:ROS_DOMAIN_ID=\d+\s+)?python3 tools/(px4_(?:io|setup)\.py)(?:\s+(.*))?$')
LAUNCH = re.compile(
    r'^(?:python3(?: -B)?|"\$(?:ISAAC|\{ISAAC\})/python\.sh")\s+(run(?:_isaac)?\.py)\s+(.+)$'
)


def examples(source, pattern=LAUNCH):
    """提取 shell 独立行及 Markdown 行内代码，保留引号和源文件行号。"""
    lines = iter(enumerate(source.splitlines(), 1))
    for number, line in lines:
        while line.endswith("\\"):
            line = line[:-1] + " " + next(lines, (None, ""))[1].lstrip()
        for raw in [line, *re.findall(r"`([^`]+)`", line)]:
            match = pattern.match(raw.strip())
            if match:
                yield number, match[1], shlex.split(match[2] or "", comments=True)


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
        for doc in MANUALS:
            name = doc.name
            source = doc.read_text(encoding="utf8")
            commands = list(examples(source))
            if name in ros_manual.SOURCES:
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

    def test_px4_examples(self):
        # 安装命令只走参数解析。接入命令强制预览，包括带有 -- 的算法命令。
        seen = set()
        with patch.dict("os.environ", {"ROS_DISTRO": "humble", "PX4_UXRCE_DDS_NS": ""}), \
             patch.object(px4_io, "load_versions", return_value={}), \
             patch.object(px4_io, "check") as online, patch("os.execvp") as execute:
            for doc in MANUALS:
                for n, script, args in examples(doc.read_text(encoding="utf8"), PX4_TOOL):
                    seen.add(script)
                    with self.subTest(file=doc.name, line=n, command=[script, *args]):
                        log = io.StringIO()
                        with redirect_stdout(log), redirect_stderr(log):
                            if script == "px4_setup.py":
                                px4_setup.options(args)
                            else:
                                self.assertEqual(px4_io.main(["--dry-run", *args]), 0, log.getvalue())
            online.assert_not_called()
            execute.assert_not_called()
        self.assertEqual(seen, {"px4_setup.py", "px4_io.py"})

    def test_offline_manual_matches_sources(self):
        html = (ROOT / "docs/ROS_USAGE.html").read_text(encoding="utf8")
        self.assertTrue(html == ros_manual.build(), "分册或话题已变更，请运行 python3 tools/ros_manual.py")
        self.assertTrue(ros_manual.GUIDE.read_text(encoding="utf8") == ros_manual.guide_text(),
                        "运动参数已变更，请运行 python3 tools/ros_manual.py")
        for section in ros_manual.SOURCES.values():
            self.assertIn(f'<section id="{section}"', html)
        for kind in ("quad", "plane"):
            rows = ros_manual.topics()[kind]["rows"]
            self.assertEqual(len(rows), len({r[0] for r in rows}))
            for path, ros1, ros2, group, _ in rows:
                if path.startswith("/fmu/"):
                    self.assertIsNone(ros1)
                    self.assertTrue(ros2.startswith("px4_msgs/msg/"))
                    self.assertEqual(group == "px4_cmd", path.startswith("/fmu/in/"))
                if group == "mavros":
                    self.assertIsNone(ros2)
                    self.assertIn(path, html.split('<section id="mavros"')[1].split("</section>")[0])
