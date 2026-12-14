#!/usr/bin/env python3
"""在包含 pxr 的 Python 或 Isaac Sim 5.1 自带 python.sh 内核验 OpenUSD 组合结果。"""
from pathlib import Path
import json
import sys
from xml.etree import ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))
from fleet.assemble import NAME


def check():
    from pxr import Usd,UsdGeom,UsdPhysics
    info=json.loads((ROOT/'isaac/manifest.json').read_text('utf8'))
    files=sorted((ROOT/'isaac/stages').glob('*.usda'))
    if len(files)!=len(info['maps'])+len(info['demos']):raise ValueError('入口层数量与清单不符')
    for entry in [*files, ROOT/'isaac/Qinglan_Highlands.usda']:
        stage=Usd.Stage.Open(str(entry))
        if not stage or not stage.GetDefaultPrim():raise ValueError('无法打开 '+str(entry))
        if stage.GetCompositionErrors():raise ValueError(str(stage.GetCompositionErrors()))
        if UsdGeom.GetStageUpAxis(stage)!='Z' or abs(UsdGeom.GetStageMetersPerUnit(stage)-1)>1e-9:
            raise ValueError('坐标单位不一致')
        maps=stage.GetPrimAtPath('/World/Map')
        if not maps or not stage.GetPrimAtPath('/World/physicsScene'):raise ValueError('缺少环境或物理场景')
        scene='highlands' if entry.stem=='Qinglan_Highlands' else entry.stem
        if scene in info['maps']:
            count=sum(prim.HasAPI(UsdPhysics.CollisionAPI) for prim in Usd.PrimRange(maps))
            target=info['maps'][scene]['collisions']
            if count!=target:raise ValueError(f'{entry.name} 碰撞体 {count}/{target}')
        for kind,pose in info['demos'].get(entry.stem,[]):
            model=ET.parse(ROOT/'models'/NAME[kind]/'model.sdf').find('model')
            name=model.get('name')
            base='/World/'+name+'/'
            driven={p.findtext('joint_name') for p in model.findall('plugin')
                    if p.get('name','').endswith(('::JointController','::JointPositionController'))}
            for p in model.findall('plugin'):
                if p.get('name','').endswith('::DiffDrive'):
                    driven.update(p.findtext(k) for k in ('left_joint','right_joint'))
            for link in model.findall('link'):
                path=base+link.get('name')
                body=stage.GetPrimAtPath(path)
                if not body or not body.HasAPI(UsdPhysics.RigidBodyAPI):raise ValueError(path)
                for s in link.findall('sensor'):
                    p=stage.GetPrimAtPath(path+'/'+s.get('name'))
                    if not p or (s.find('camera') is not None and not p.IsA(UsdGeom.Camera)):
                        raise ValueError('缺少传感器 '+path+'/'+s.get('name'))
            for joint in model.findall('joint'):
                path=base+'Joints/'+joint.get('name')
                obj=UsdPhysics.Joint(stage.GetPrimAtPath(path))
                if not obj:raise ValueError(path)
                if joint.get('name') in driven:
                    drive=UsdPhysics.DriveAPI.Get(obj.GetPrim(),'angular')
                    if (not drive or drive.GetTargetVelocityAttr().Get()!=0 or
                            drive.GetTargetPositionAttr().Get()!=0 or not drive.GetMaxForceAttr().Get()>0):
                        raise ValueError('关节驱动缺失、力矩异常或初始目标不为零 '+path)
                for endpoint,role in ((obj.GetBody0Rel(),'parent'),(obj.GetBody1Rel(),'child')):
                    if list(map(str,endpoint.GetTargets()))!=[base+joint.findtext(role)]:raise ValueError(path+' '+role)
        print('通过',entry.name,flush=True)
    print('已完成 OpenUSD 原生解析。此检查不运行车辆、飞控或 ROS 2。')


def main():
    app=None
    try:
        try:
            from pxr import Usd,UsdPhysics
        except ImportError:
            from isaacsim import SimulationApp
            app=SimulationApp({'headless':True})
        check()
    finally:
        if app:app.close()


if __name__=='__main__':
    try:main()
    except ImportError as e:
        sys.exit(f'需要含 pxr 的 Python 或使用 $ISAAC/python.sh tools/check_usd.py。{e}')
