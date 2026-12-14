"""保证移动源文件或重新生成资产后，指南中的入口仍然可用。"""
from html import unescape
from pathlib import Path
import re
import unittest
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
GUIDE = ROOT / "青岚仿真指南.html"
DOCS = ROOT / "docs"
PREVIEWS = DOCS / "previews"
MD_LINK = re.compile(r"\]\(([^)]+)\)")
HTML_LINK = re.compile(r"""(?:href|src)=["']([^"']+)["']""")
COMMAND = re.compile(
    r"""(?:python3(?: -B)?|python\.sh"|bash|rviz2 -d|gz sim -r) """
    r"([\w./-]+\.(?:py|sh|rviz|sdf))\b"
)


class WorkspaceLayout(unittest.TestCase):
    def test_document_links(self):
        # 本地链接相对于所在文档。预览页也有返回指南及跨页的链接。
        pages = (GUIDE, DOCS / "ROS_USAGE.html")
        anchors = {p: set(re.findall(r'\bid="([^"]+)"', p.read_text(encoding="utf8"))) for p in pages}
        for doc in [ROOT / "README.md", *pages, *DOCS.glob("*.md"), *PREVIEWS.glob("*_3D.html")]:
            text = doc.read_text(encoding="utf8")
            pattern = MD_LINK if doc.suffix == ".md" else HTML_LINK
            for link in pattern.findall(text):
                url = urlsplit(unescape(link))
                if url.scheme or url.netloc:
                    continue
                path = (doc.parent / unquote(url.path)).resolve() if url.path else doc
                with self.subTest(document=doc.name, link=link):
                    self.assertTrue(path.is_relative_to(ROOT), path)
                    self.assertTrue(path.exists(), path)
                    if url.fragment and path in anchors:
                        self.assertIn(unquote(url.fragment), anchors[path])

    def test_examples_from_root(self):
        # 文档已移入 docs/，但示例命令仍在工程根目录执行。
        for doc in [ROOT / "README.md", GUIDE, *DOCS.glob("*.md")]:
            for command in set(COMMAND.findall(doc.read_text(encoding="utf8"))):
                with self.subTest(document=doc.name, command=command):
                    self.assertTrue((ROOT / command).is_file(), command)

    def test_generated_file_locations(self):
        for name in ("Qinglan", "Terrain", "Fleet", "Rover"):
            self.assertTrue((PREVIEWS / f"{name}_3D.html").is_file())
        self.assertTrue((ROOT / "maps/zones.json").is_file())
        self.assertTrue((ROOT / "maps/routes/waypoints.csv").is_file())
        self.assertTrue((ROOT / "ros2/example/sim.sdf").is_file())
        # Nav2 的 YAML 以配置文件所在目录为基准查找栅格图像。
        grids = ROOT / "maps/grids"
        for area in ("gates", "detour", "maze"):
            for frame in ("lab", "full"):
                cfg = grids / f"{area}_{frame}.yaml"
                match = re.search(r"^image:\s*(\S+)", cfg.read_text(encoding="utf8"), re.M)
                self.assertIsNotNone(match, cfg)
                self.assertEqual(match[1].strip("'\""), f"{area}.png")
                self.assertTrue((grids / f"{area}.png").is_file())
