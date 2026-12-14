"""从内存生成的 USDA 核对车辆几何、传感器和物理树。环境有 pxr 时再原生解析。"""
from __future__ import annotations

import ast
from importlib.util import find_spec
import math
from pathlib import Path
import re
import tempfile
import unittest

from fleet.assemble import VEHICLES, vehicle_model
from fleet.profiles import NEW, LEGS
from isaac.vehicles import mul, pose, rotate, write_vehicle


def block(text, kind, name):
    label = f'def {kind} "{name}"'
    start = text.index(label)
    depth = 0
    for pos in range(text.index('{', start),len(text)):
        if text[pos]=='{':
            depth += 1
        if text[pos]=='}':
            depth -= 1
            if not depth:
                return text[start:pos+1]
    raise AssertionError('不完整的 USD 块 '+label)


def attr(text, field):
    value = re.search(r'\s'+re.escape(field)+r' = (.+)',text)
    if not value:
        raise AssertionError('缺少属性 '+field)
    return ast.literal_eval(value[1])


class VehicleExport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.models = {k:vehicle_model(k) for k in VEHICLES}
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.paths = {k:write_vehicle(m,Path(tmp.name)/(k+'.usda')) for k,m in cls.models.items()}
        cls.docs = {k:p.read_text('utf-8') for k,p in cls.paths.items()}

    def near(self,a,b):
        self.assertEqual(len(a),len(b))
        for x,y in zip(a,b):
            self.assertAlmostEqual(x,y,places=8)

    def test_topology_and_bindings(self):
        for k,m in self.models.items():
            d=self.docs[k]
            self.assertTrue(d.startswith('#usda 1.0\n'))
            self.assertIn('upAxis = "Z"',d)
            self.assertEqual(attr(d,'metersPerUnit'),1)
            self.assertEqual(attr(d,'defaultPrim'),m.get('name'))
            self.assertEqual(d.count('"PhysicsArticulationRootAPI"'),1)
            self.assertEqual(d.count('"PhysicsRigidBodyAPI"'),len(m.findall('link')))
            self.assertEqual(d.count('"PhysicsCollisionAPI"'),len(m.findall('.//collision')))
            self.assertEqual(d.count('rel material:binding ='),len(m.findall('.//visual')))
            self.assertEqual(d.count('rel material:binding:physics ='),len(m.findall('.//collision')))
            self.assertEqual(d.count('custom string ql:sensorType'),len(m.findall('.//sensor')))
            self.assertEqual(d.count('{'),d.count('}'))
            names = set(re.findall(r'def Material "(\w+)"',d))
            self.assertTrue(names)
            for ref in re.findall(r'/Looks/(\w+)',d):
                self.assertIn(ref,names)
            self.assertIn('"PhysicsArticulationRootAPI"',block(d,'Xform','base_link'))

    def test_link_poses_and_inertia(self):
        for k,m in self.models.items():
            for link in m.findall('link'):
                body=block(self.docs[k],'Xform',link.get('name'))
                self.near(attr(body,'xformOp:translate'),pose(link)[0])
                self.near(attr(body,'xformOp:orient'),pose(link)[1])
                i=link.find('inertial')
                self.assertAlmostEqual(attr(body,'physics:mass'),float(i.findtext('mass')))
                self.near(attr(body,'physics:centerOfMass'),pose(i)[0])
                self.near(attr(body,'physics:diagonalInertia'),
                          [float(i.findtext('inertia/'+axis)) for axis in ('ixx','iyy','izz')])

    def test_world_joint_frames_coincide(self):
        for k,m in self.models.items():
            for j in m.findall('joint'):
                kind = 'PhysicsRevoluteJoint' if j.get('type')=='revolute' else 'PhysicsFixedJoint'
                usd=block(self.docs[k],kind,j.get('name'))
                frames=[]
                for idx,tag in enumerate(('parent','child')):
                    name=j.findtext(tag)
                    self.assertIn(f'rel physics:body{idx} = </{m.get("name")}/{name}>',usd)
                    xyz,q=pose(m.find(f"link[@name='{name}']"))
                    shift=rotate(q,attr(usd,f'physics:localPos{idx}'))
                    origin=tuple(x+t for x,t in zip(xyz,shift))
                    frames.append((origin,mul(q,attr(usd,f'physics:localRot{idx}'))))
                for a,b in zip(*frames):
                    self.near(a,b)
                if kind=='PhysicsRevoluteJoint':
                    axis=attr(usd,'physics:axis')
                    self.assertEqual(axis,'XYZ'[j.findtext('axis/xyz').split().index('1')])
                    for limit in ('lower','upper'):
                        value=float(j.findtext('axis/limit/'+limit))
                        if abs(value)<1e12:
                            self.assertAlmostEqual(attr(usd,'physics:'+limit+'Limit'),math.degrees(value))

    def test_drives(self):
        for kind,m in self.models.items():
            driven={p.findtext('joint_name') for p in m.findall('plugin')
                    if p.get('name').endswith(('::JointController','::JointPositionController'))}
            for plugin in m.findall('plugin'):
                if plugin.get('name').endswith('::DiffDrive'):
                    driven.update(plugin.findtext(side) for side in ('left_joint','right_joint'))
            for joint in m.findall("joint[@type='revolute']"):
                name=joint.get('name')
                j=block(self.docs[kind],'PhysicsRevoluteJoint',name)
                self.assertEqual('PhysicsDriveAPI:angular' in j,name in driven)
                if name in driven:
                    prefix='drive:angular:physics:'
                    self.assertGreater(attr(j,prefix+'damping'),0)
                    self.assertEqual(attr(j,prefix+'stiffness')==0,name in ('wheel_rl','wheel_rr','left_wheel_joint','right_wheel_joint'))
                    self.assertEqual(attr(j,prefix+'targetVelocity'),0)
                    self.assertEqual(attr(j,prefix+'targetPosition'),0)
                    if kind in NEW:
                        self.assertAlmostEqual(attr(j,prefix+'maxForce'),float(joint.findtext('axis/limit/effort')))
                        self.assertAlmostEqual(attr(j,'physxJoint:maxJointVelocity'),
                                               math.degrees(float(joint.findtext('axis/limit/velocity'))))
                    if kind in LEGS:
                        plugin=next(p for p in m.findall('plugin') if p.findtext('joint_name')==name)
                        self.assertAlmostEqual(attr(j,prefix+'stiffness'),math.radians(float(plugin.findtext('p_gain'))))

    def test_camera_axes_intrinsics_and_lidars(self):
        for k,m in self.models.items():
            for s in m.iter('sensor'):
                camera=s.find('camera')
                d=block(self.docs[k],'Xform' if camera is None else 'Camera',s.get('name'))
                self.assertEqual(attr(d,'ql:sensorType'),s.get('type'))
                self.near(attr(d,'xformOp:translate'),pose(s)[0])
                q=attr(d,'xformOp:orient')
                if camera is not None:
                    self.near(rotate(q,(0,0,-1)),rotate(pose(s)[1],(1,0,0)))
                    self.near(rotate(q,(0,1,0)),rotate(pose(s)[1],(0,0,1)))
                    a=attr(d,'horizontalAperture')
                    b=attr(d,'verticalAperture')
                    w,h=attr(d,'ql:resolution')
                    self.assertAlmostEqual(w/h,a/b)
                    self.assertAlmostEqual(2*math.atan2(a,2*attr(d,'focalLength')),
                                           float(camera.findtext('horizontal_fov')))
                else:
                    self.near(q,pose(s)[1])
                if s.get('type')=='gpu_lidar':
                    self.assertEqual(attr(d,'ql:samples'),tuple(int(s.findtext('lidar/scan/'+axis+'/samples'))
                                                                for axis in ('horizontal','vertical')))

    def test_reject_ambiguous_reference(self):
        model=vehicle_model('quad')
        model.find("link[@name='rotor_0']/pose").set('relative_to','other')
        with self.assertRaises(ValueError):
            write_vehicle(model,self.paths['quad'].with_name('invalid.usda'))


if find_spec('pxr') is not None:
    class NativeOpenUSD(unittest.TestCase):
        def test_open_models(self):
            from pxr import Usd, UsdGeom, UsdPhysics
            with tempfile.TemporaryDirectory() as tmp:
                for k in VEHICLES:
                    m=vehicle_model(k)
                    layer=write_vehicle(m,Path(tmp)/(k+'.usda'))
                    stage=Usd.Stage.Open(str(layer))
                    self.assertEqual(stage.GetDefaultPrim().GetName(),m.get('name'))
                    prims=list(stage.Traverse())
                    self.assertEqual(sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in prims),
                                     len(m.findall('link')))
                    self.assertEqual(sum(p.IsA(UsdGeom.Camera) for p in prims),
                                     len(m.findall('.//sensor/camera')))
                    for prim in prims:
                        if prim.IsA(UsdPhysics.Joint):
                            joint=UsdPhysics.Joint(prim)
                            for r in (joint.GetBody0Rel(),joint.GetBody1Rel()):
                                self.assertTrue(stage.GetPrimAtPath(r.GetTargets()[0]))
