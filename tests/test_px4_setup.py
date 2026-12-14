"""只用临时目录和模拟构建验证安装器，不运行 git、make、colcon 或飞控。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools import px4_setup as setup


class TestPx4Setup(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name).resolve()
        self.root = self.home/"test root"
        self.env = self.root/"jazzy/setup.bash"
        for p in (patch.dict(os.environ, {"ROS_DISTRO": "jazzy", "PX4_HOME": ""}),
                  patch.object(Path, "home", return_value=self.home),
                  patch.object(setup.sys, "platform", "linux"),
                  patch.object(setup.shutil, "which", return_value="/bin/test")):
            p.start()
            self.addCleanup(p.stop)
        self.log = io.StringIO()
        self.commands = []
        mock = patch.object(setup.subprocess, "run", side_effect=self.simulate)
        mock.start()
        self.addCleanup(mock.stop)
        git = patch.object(setup.subprocess, "check_output", return_value="tag-hash")
        self.git = git.start()
        self.addCleanup(git.stop)

    @staticmethod
    def make_file(path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("fixture", encoding="utf-8")
        path.chmod(0o755)
        return path

    def simulate(self, cmd, *, cwd, check):
        self.commands.append(cmd)
        self.assertTrue(check)
        if cmd[0] == "git":
            (cwd/"src/.git").mkdir(parents=True)
        elif cmd[0] == "make":
            self.make_file(cwd/"build/px4_sitl_default/bin/px4")
        elif cmd[0] == "colcon":
            self.make_file(cwd/"install/local_setup.bash")
            path = "bin/MicroXRCEAgent" if cwd.name.startswith("agent") else "share/px4_msgs/package.xml"
            self.make_file(cwd/"install"/path)
        else:
            self.fail(f"意外调用 {cmd}")

    def invoke(self, *args):
        with redirect_stdout(self.log), redirect_stderr(self.log):
            return setup.main(["--root", str(self.root), *args])

    def test_preview_is_read_only_and_distro_specific(self):
        self.assertEqual(self.invoke("--ros-distro", "humble"), 0)
        self.assertIn("v2.4.2", self.log.getvalue())
        self.assertIn("v1.16.2", self.log.getvalue())
        self.assertFalse(self.root.exists())
        self.assertEqual(self.commands, [])
        self.git.assert_not_called()

    def test_isolated_install_and_repeat(self):
        self.assertEqual(self.invoke("--install"), 0, self.log.getvalue())
        self.assertEqual([cmd[0] for cmd in self.commands], ["git", "make", "git", "colcon", "git", "colcon"])
        self.assertIn("--recursive", self.commands[0])
        self.assertEqual(self.commands[1], ["make", "px4_sitl"])
        self.assertIn("v2.4.3", self.commands[2])
        self.assertIn("v1.16.2", self.commands[4])
        self.assertIn("--merge-install", self.commands[5])
        content = self.env.read_text(encoding="utf-8")
        for var in ("PX4_HOME=", "PX4_AGENT_PREFIX=", "PX4_MSGS_PREFIX=", "local_setup.bash"):
            self.assertIn(var, content)
        self.assertEqual(self.invoke("--install"), 0)
        self.assertEqual(len(self.commands), 6)
        self.assertEqual(self.env.read_text(encoding="utf-8"), content)

    def test_humble_colcon_and_source_path(self):
        os.environ["ROS_DISTRO"] = "humble"
        self.assertEqual(self.invoke("--install", "--components", "agent", "msgs"), 0)
        self.assertIn("v2.4.2", self.commands[0])
        script = self.root/"humble/setup.bash"
        self.assertIn("/opt/ros/humble/setup.bash", script.read_text(encoding="utf-8"))
        self.assertFalse(self.env.exists())

    def test_modified_checkout_not_rebuilt(self):
        folder = self.root/"jazzy/msgs-v1.16.2"
        (folder/"src/.git").mkdir(parents=True)
        self.make_file(folder/".qinglan-source")
        self.assertEqual(self.invoke("--install", "--components", "msgs"), 1)
        self.assertEqual(self.commands, [])
        self.assertFalse(self.env.exists())

    def test_explicit_component_preserves_previous_settings(self):
        existing = self.home/"px4's existing"
        binary = self.make_file(existing/"build/px4_sitl_default/bin/px4")
        os.environ["PX4_HOME"] = str(existing)
        self.assertEqual(self.invoke("--components", "px4", "--install"), 0)
        self.assertEqual(self.commands, [])
        self.assertNotIn("ROS_DISTRO", self.env.read_text(encoding="utf-8"))
        self.assertEqual(self.invoke("--components", "msgs", "--install"), 0)
        saved = setup.read_setup(self.env, "jazzy")
        self.assertEqual(saved["px4"], str(existing))
        self.assertEqual(set(saved), {"px4", "msgs"})
        self.assertEqual(binary.read_text(), "fixture")

    def test_invalid_external_source_not_built(self):
        old = self.home/"old"
        old.mkdir()
        self.assertEqual(self.invoke("--components", "px4", "--install", "--px4", str(old)), 1)
        self.assertEqual(list(old.iterdir()), [])
        self.assertEqual(self.commands, [])

    def test_wrong_ros_environment_and_project_root_rejected(self):
        self.assertEqual(self.invoke("--components", "agent", "--install", "--ros-distro", "humble"), 1)
        self.assertFalse(self.root.exists())
        with patch.object(setup, "PROJECT", self.home):
            self.assertEqual(self.invoke("--install"), 1)
        self.assertEqual(self.commands, [])

    def test_preexisting_directory_or_custom_bash_not_overwritten(self):
        path = self.root/"jazzy/agent-v2.4.3/src/CMakeLists.txt"
        self.make_file(path)
        self.assertEqual(self.invoke("--install"), 1)
        self.assertEqual(path.read_text(), "fixture")
        self.make_file(self.env)
        self.assertEqual(self.invoke("--install", "--components", "msgs"), 1)
        self.assertEqual(self.env.read_text(), "fixture")
        self.assertEqual(self.commands, [])

    def test_external_prefixes_skip_download(self):
        existing = self.home/"existing"
        for path in ("bin/MicroXRCEAgent", "share/px4_msgs/package.xml", "local_setup.bash"):
            self.make_file(existing/path)
        self.assertEqual(self.invoke("--install", "--components", "agent", "msgs",
                                     "--agent-prefix", str(existing), "--msgs-prefix", str(existing)), 0)
        self.assertEqual(self.commands, [])
        self.assertNotIn("PX4_HOME", self.env.read_text(encoding="utf-8"))

    def test_external_isolated_colcon_workspace(self):
        existing = self.home/"ros2_ws/install"
        self.make_file(existing/"local_setup.bash")
        self.make_file(existing/"px4_msgs/share/px4_msgs/package.xml")
        self.assertEqual(self.invoke("--install", "--components", "msgs",
                                     "--msgs-prefix", str(existing)), 0)
        self.assertFalse(self.commands)
        self.assertEqual(setup.read_setup(self.env, "jazzy")["msgs"], str(existing))

    def test_no_output_after_build_is_failure(self):
        with patch.object(setup.subprocess, "run"):
            self.assertEqual(self.invoke("--install", "--components", "msgs"), 1)
        self.assertFalse(self.env.exists())


if __name__ == "__main__":
    unittest.main()
