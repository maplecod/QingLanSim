"""真实装配的地面模型配合 USD 和 ROS 接口替身，验证物理驱动和反馈。"""
from array import array
from contextlib import redirect_stderr
import io
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import Mock, patch

from fleet.articulation import joint_table
from fleet.assemble import NAME, spawn_for
from fleet.controller import CHANNELS
from fleet.profiles import LEGS, NEW, ROAD, load
from isaac.driving import Driver, LeggedDriver
from isaac.sensing import devices
from isaac.vehicles import mul, quat
import run_isaac as sim


class Rig:
    """给定模拟刚体位姿，分别记录属性写入、消息和订阅回调。"""
    def __init__(self, kind):
        self.root = "/World/" + NAME[kind] + "/"
        self.channels, self.outputs, self.positions, self.velocities = {}, {}, {}, {}
        self.rotations = {}
        self.stage = NS(GetPrimAtPath=lambda path: path)
        self.node = NS(create_publisher=self.publisher, create_subscription=self.subscription,
                       get_logger=Mock())
        self.modules = {
            "pxr": NS(UsdPhysics=NS(DriveAPI=NS(Get=self.drive)),
                      UsdGeom=NS(XformCache=lambda: NS(GetLocalToWorldTransform=self.matrix))),
            "builtin_interfaces.msg": NS(Time=NS),
            "std_msgs.msg": NS(Float64=NS),
            "sensor_msgs.msg": NS(JointState=lambda: NS(header=NS())),
            "nav_msgs.msg": NS(Odometry=lambda: NS(header=NS(), pose=NS(pose=NS(position=NS(), orientation=NS())),
                                twist=NS(twist=NS(linear=NS(),angular=NS())))),
            "tf2_msgs.msg": NS(TFMessage=NS),
            "geometry_msgs.msg": NS(Twist=NS, TransformStamped=lambda: NS(
                header=NS(), transform=NS(translation=NS(),rotation=NS()))),
        }

    def drive(self, path, axis):
        if not path.startswith(self.root+"Joints/") or axis != "angular":
            raise ValueError(path)
        name = path.rsplit("/",1)[-1]
        return NS(GetTargetPositionAttr=lambda: NS(Set=lambda a: self.positions.update({name:a})),
                  GetTargetVelocityAttr=lambda: NS(Set=lambda v: self.velocities.update({name:v})))

    def matrix(self, path):
        q = mul(quat(0.,0.,.7), self.rotations.get(path.removeprefix(self.root), (1.,0.,0.,0.)))
        rotation = NS(GetReal=lambda:q[0], GetImaginary=lambda:q[1:])
        return NS(ExtractRotationQuat=lambda:NS(GetNormalized=lambda:rotation),
                  ExtractTranslation=lambda:(2.,4.,.8))

    def publisher(self, cls, topic, depth):
        self.outputs[topic] = []
        return NS(publish=self.outputs[topic].append)

    def subscription(self, cls, topic, callback, depth):
        self.channels[topic] = callback
        return callback


class IsaacGround(TestCase):
    def test_custom_stage_and_devices(self):
        for kind in NEW:
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as folder:
                root = Path(folder)
                config = root/"test.toml"
                config.write_text(f'platform = "{kind}"\n[[sensors]]\nkind = "depth"\n'
                                  'name = "test_camera"\nxyz = [0.31,0.0,0.26]\n'
                                  'topic = "/test/video"\n', encoding="utf8")
                options = sim.options([kind,"--ros","--config",str(config)])
                self.assertEqual(options.world,"starter")
                stage, members = sim.prepare(options,root)
                self.assertEqual(members,[(kind,spawn_for(kind,"starter"))])
                self.assertIn("configured_"+kind+".usda@",stage.read_text(encoding="utf8"))
                asset = (root/("configured_"+kind+".usda")).read_text(encoding="utf8")
                self.assertIn('def Camera "test_camera"',asset)
                self.assertEqual(asset.count("ql:sensorType"),2)
                models = sim.sensor_models(options,members)
                self.assertEqual({d.topic for d in devices(models,load(kind,config))},
                                 {"/test/video",f"/{kind}/imu"})
                self.assertEqual(sim.passive_bodies(None,members,object()),{})
                if kind in LEGS:
                    with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                        sim.options([kind,"--drive-test"])
                else:
                    self.assertEqual(sim.options([kind,"--drive-test"]).world,"starter")

    def test_road_drives(self):
        for kind in ROAD:
            rig = Rig(kind)
            cfg = load(kind)
            with self.subTest(kind=kind), patch.dict(sys.modules,rig.modules):
                driver = Driver(rig.stage,cfg,rig.node)
                rig.channels[f"/{kind}/cmd_vel"](NS(linear=NS(x=1.),angular=NS(z=.2)))
                driver.tick(.02)
                self.assertEqual(driver.ctrl.radius,cfg["vehicle"]["radius"])
                self.assertEqual(set(rig.positions),set(CHANNELS[:2]))
                self.assertEqual(set(rig.velocities),set(CHANNELS[2:]))
                self.assertGreater(rig.positions["steer_left"],rig.positions["steer_right"])
                self.assertLess(rig.velocities["wheel_rl"],rig.velocities["wheel_rr"])
                for name, value in {**rig.positions, **rig.velocities}.items():
                    msg, = rig.outputs[f"/{kind}/actuator/{name}"]
                    self.assertAlmostEqual(math.degrees(msg.data), value)
                driver.hold()
                self.assertEqual(set((*rig.positions.values(),*rig.velocities.values())),{0.})

    def test_servo_limits_and_measured_feedback(self):
        for kind in LEGS:
            rig = Rig(kind)
            joints = joint_table(kind)
            end = joints[-1]
            name = end["name"]
            maps = Mock()
            with self.subTest(kind=kind), patch.dict(sys.modules,rig.modules):
                driver = LeggedDriver(rig.stage,kind,rig.node)
                driver.tick(.02,map_publisher=maps)
                self.assertEqual(rig.positions,dict.fromkeys((j["name"] for j in joints),0.))
                submit = rig.channels[f"/{kind}/joint_targets"]
                submit(NS(name=[name],position=array("d",[.5])))
                submit(NS(name=[name,joints[0]["name"]],position=[.2,math.nan]))
                self.assertEqual(driver.targets[name],.5)
                rig.node.get_logger.return_value.warning.assert_called_once()
                # 假定关节实际为 0.03 rad，与位置目标和限速后的驱动目标均不同。
                rig.rotations[end["child"]] = quat(*(.03*a for a in end["axis"]))
                driver.tick(.04,map_publisher=maps)
                self.assertAlmostEqual(rig.positions[name],math.degrees(min(.5,end["velocity"]*.02)))
                state = rig.outputs[f"/{kind}/joint_states"][-1]
                self.assertEqual(state.name,[j["name"] for j in joints])
                self.assertAlmostEqual(state.position[-1],.03)
                self.assertAlmostEqual(state.velocity[-1],1.5)
                frames = rig.outputs["/tf"][-1].transforms
                self.assertEqual({f.child_frame_id for f in frames},
                                 {"base_link",*(j["child"] for j in joints)})
                self.assertTrue(all(f.header.stamp==state.header.stamp for f in frames))
                vehicle, stamp, world, odom = maps.publish_world.call_args.args
                self.assertEqual((vehicle,stamp),(kind,state.header.stamp))
                self.assertEqual(odom[:3],(0.,0.,0.))
                for actual, expected in zip(odom[3:],(0.,0.,0.,1.)):
                    self.assertAlmostEqual(actual,expected)
                self.assertEqual(world[:3],(2.,4.,.8))
                self.assertEqual(rig.outputs[f"/{kind}/odom"][-1].header.stamp,stamp)
                driver.tick(0.)
                self.assertEqual(set(rig.positions.values()),{0.})
                self.assertFalse(rig.velocities)
