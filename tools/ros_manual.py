#!/usr/bin/env python3
"""从 ROS、PX4 分册与项目默认接口生成离线使用手册。"""
from html import escape
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(ROOT))

from qinglan_io.compat import manifest
from qinglan_io.px4 import bindings
from tools.ros_interfaces import ports_for

DOCS = ROOT / "docs"
SOURCES = {"ROS1.md": "ros1", "ROS2.md": "ros2", "ROS_DEVELOPMENT.md": "dev",
           "PX4_IO.md": "px4", "PX4_SETUP.md": "setup", "PX4_MAVROS.md": "mavros"}
LABELS = {"rover": "双轮差速车", "car": "四轮巡检车", "sedan": "轿车", "offroad": "越野车",
          "humanoid": "人形机器人", "quadruped": "机器狗", "quad": "四旋翼", "plane": "固定翼"}
TOKEN = re.compile(r"`([^`]+)`|(!?)\[([^\]]+)\]\(([^)]+)\)|\*\*([^*]+)\*\*")
LIST = re.compile(r"^(-|\d+\.)\s+(.+)")


def inline(s):
    parts = []
    pos = 0
    for tok in TOKEN.finditer(s):
        parts.append(escape(s[pos:tok.start()]))
        code, image, label, link, strong = tok.groups()
        if code:
            parts.append("<code>" + escape(code) + "</code>")
        elif strong:
            parts.append("<strong>" + inline(strong) + "</strong>")
        elif image:
            parts.append(f'<img src="{escape(link)}" alt="{escape(label)}" loading="lazy">')
        else:
            if link in SOURCES:
                link = "#" + SOURCES[link]
            if link.startswith("ROS_USAGE.html"):
                link = link.split(".html", 1)[1] or "#home"
            parts.append(f'<a href="{escape(link)}">{inline(label)}</a>')
        pos = tok.end()
    return "".join(parts) + escape(s[pos:])


def cells(line):
    # 命令中的管道不能被当作表格的列分隔符。
    row = re.split(r"(?<!\\)\|(?=(?:[^`]*`[^`]*`)*[^`]*$)", line.strip().strip("|"))
    return [s.strip().replace(r"\|", "|") for s in row]


def render(source, prefix):
    """只处理手册实际使用的标题、段落、列表、表格、引语和围栏代码块。"""
    lines = iter(source.splitlines())
    out = []
    heading = 0
    listing = None
    for raw in lines:
        line = raw.strip()
        item = LIST.match(line)
        kind = ("ul" if item[1] == "-" else "ol") if item else None
        if listing != kind:
            if listing:
                out.append(f"</{listing}>")
            listing = kind
            if listing:
                out.append(f"<{listing}>")
        if not line:
            continue
        if item:
            out.append("<li>" + inline(item[2]) + "</li>")
        elif line.startswith("```"):
            body = []
            for block in lines:
                if block.strip() == "```":
                    break
                body.append(block)
            else:
                raise ValueError(prefix + " 有未闭合的代码块")
            lang = line[3:].strip() or "text"
            out.append(f'<pre data-lang="{escape(lang)}"><code>' + escape("\n".join(body)) + "</code></pre>")
        elif line.startswith("|"):
            titles = cells(line)
            sep = cells(next(lines, ""))
            if len(titles) != len(sep) or not all(re.fullmatch(r":?-+:?", x) for x in sep):
                raise ValueError("表格标题异常 " + line)
            out.append('<div class="scroll"><table><thead><tr>' +
                       "".join(f"<th>{inline(s)}</th>" for s in titles) + "</tr></thead><tbody>")
            for row in lines:
                if not row.strip():
                    break
                data = cells(row)
                if not row.startswith("|") or len(data) != len(titles):
                    raise ValueError("表格列数异常 " + row)
                out.append("<tr>" + "".join(f"<td>{inline(s)}</td>" for s in data) + "</tr>")
            out.append("</tbody></table></div>")
        elif re.match(r"^#{1,4} ", line):
            marker, text = line.split(" ", 1)
            level = len(marker)
            if level == 1:
                out.append(f'<h1>{inline(text)}</h1>')
            else:
                heading += 1
                out.append(f'<h{level} id="{prefix}-{heading}">{inline(text)}</h{level}>')
        elif line.startswith("> "):
            out.append("<blockquote>" + inline(line[2:]) + "</blockquote>")
        elif line not in ("---", "***"):
            out.append("<p>" + inline(line) + "</p>")
    if listing:
        out.append(f"</{listing}>")
    return "\n".join(out)


def topics():
    result = {}
    for kind, label in LABELS.items():
        ports = ports_for(kind, pad=kind == "quad")
        rows = manifest(ports, sensors=True, control=kind != "quad")
        result[kind] = dict(name=label, rows=[
            [r["topic"], r["ros1_type"], r["ros2_type"], r["group"], r["frame_id"] or ""]
            for r in rows])
        if kind in ("quad", "plane"):
            # 飞控接口只加入手册，不能作为通用跨版本网关的转发清单。
            display = result[kind]["rows"]
            _, routes = bindings(ROOT / "config/px4_io.json", "sim", kind)
            for binding in routes:
                p = binding.port
                if p.group == "extra":
                    group = "extra"
                elif p.topic.startswith("/fmu/"):
                    group = "px4_cmd" if p.input_to_sim else "px4_state"
                else:
                    continue
                display.append([p.topic, None, p.ros2_type, group, ""])
            for topic, message in (("state", "mavros_msgs/State"),
                                   ("local_position/pose", "geometry_msgs/PoseStamped"),
                                   ("imu/data", "sensor_msgs/Imu")):
                display.append(["/mavros/" + topic, message, None, "mavros", ""])
    return result


def build():
    html = Path(__file__).with_suffix(".template").read_text(encoding="utf8")
    for name, key in SOURCES.items():
        body = render((DOCS / name).read_text(encoding="utf8"), key)
        html = html.replace("{{" + key + "}}", body)
    payload = json.dumps(topics(), ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    return html.replace("{{topics}}", payload)


if __name__ == "__main__":
    target = DOCS / "ROS_USAGE.html"
    target.write_bytes(build().encode("utf8"))
    print("已更新", target.name)
