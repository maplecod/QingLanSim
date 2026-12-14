"""由装配时的真实设备清单生成 RViz 1 配置。JSON 也是合法 YAML。"""
from qinglan_io.channels import aircraft
from qinglan_io.compat import manifest
from . import GROUND, NEW


def layout(members, cfg, fixed, no_map_tf):
    ground = next((k for k, _ in members if k in GROUND), None)
    base = "base_link" if ground and not fixed else "world"
    ds = [{"Class": "rviz/Grid", "Name": "Grid", "Enabled": True, "Cell Size": 1.0},
          {"Class": "rviz/TF", "Name": "TF", "Enabled": True, "Show Names": True}]
    for kind, _ in members:
        if kind in ("quad", "plane"):
            ports = aircraft(kind)
        elif fixed:
            continue
        elif kind == "rover":
            from qinglan_rover.build import channels
            ports = channels(cfg)
        else:
            from fleet.bridge import channels
            ports = channels(cfg, kind)
        for row in manifest(ports, sensors=True):
            name = row["topic"]
            msg = row["ros1_type"].split("/")[-1]
            if msg not in ("LaserScan", "PointCloud2", "Image", "PoseStamped"):
                continue
            cls = "Pose" if msg == "PoseStamped" else msg
            options = {"Class": "rviz/" + cls, "Name": name, "Enabled": True}
            if msg == "Image":
                options["Image Topic"] = name
                options["Enabled"] = kind in ("quad", "plane")
            else:
                options["Topic"] = name
                if msg == "PointCloud2":
                    options["Enabled"] = (name.endswith("/detections") or kind in ("quad", "plane") or
                                          (kind in NEW and "/lidar/" in name))
                if msg == "PoseStamped":
                    options["Enabled"] = not no_map_tf
            ds.append(options)
    return {"Panels": [{"Class": "rviz/Displays", "Name": "Displays"}],
            "Visualization Manager": {"Class": "", "Enabled": True, "Displays": ds,
                                      "Global Options": {"Fixed Frame": base, "Frame Rate": 30},
                                      "Views": {"Current": {"Class": "rviz/Orbit", "Distance": 6.,
                                                           "Pitch": .75, "Yaw": 2.5}}}}
