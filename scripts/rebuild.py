#!/usr/bin/env python3
"""从同一套地图源码和八款模型定义更新生成文件，兼容旧版参数。"""
import argparse
from pathlib import Path
import sys

if not __package__:
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fleet.assemble import ROOT,VEHICLES,build_world,export


def export_assets(gazebo_only=False, preview=True):
    """仅在隔离目录内运行。此时地图已通过几何校验。"""
    for kind in VEHICLES:
        export(kind)
        build_world(kind,ROOT/'worlds',portable=True)
    for mode in ('pad','check'):
        build_world('dock',ROOT/'worlds',portable=True,dock_start=mode)
    # 与同名 USD 示例相同的初始位姿，方便跨平台比较。
    from fleet.assemble import xml
    import tempfile
    for name in ('highlands','cave','course'):
        with tempfile.TemporaryDirectory() as folder:
            import xml.etree.ElementTree as ET
            source,_,_=build_world('car',folder,name)
            tree=ET.parse(source).getroot()
            for u in tree.iter('uri'):
                u.text=Path(u.text).relative_to(ROOT/'worlds').as_posix()
            xml(ROOT/'worlds'/('demo_car_'+name+'.sdf'),tree)
    if not gazebo_only:
        from isaac.export import generate as make_usd
        make_usd()
    if preview:
        import subprocess
        for script in ('tools/preview.py','tools/rover_preview.py','terrain/view.py','tools/ros_manual.py'):
            subprocess.run([sys.executable,'-B',str(ROOT/script)],cwd=ROOT,check=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--gazebo-only',action='store_true',help='只刷新共享地图和 Gazebo 资产，不运行跨平台测试')
    ap.add_argument('--preview',action='store_true',help='兼容旧版，此版本默认包含预览')
    args=ap.parse_args()
    from workspace import refresh
    refresh(update=True, gazebo_only=args.gazebo_only)


if __name__=='__main__':
    main()
