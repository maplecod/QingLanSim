"""纯 Python 驱动规划示例，验证相对坐标、时钟、失效停车及 ROS 2 接口。"""
import contextlib
import io
import math
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch, Mock

from tools.planner_demo import PERIOD, Planner, Pose, main, run, timestamp


def feed(controller, i, x=0., y=0., yaw=0.):
    now = PERIOD * i
    ns = round(now*1e9)
    controller.update('clock', ns, now)
    controller.update('odom', ns, now, Pose(x,y,yaw))
    return controller.tick(now, True)


def odometry(x=0.):
    return NS(header=NS(frame_id='odom',stamp=NS(sec=2,nanosec=0)), child_frame_id='base_link',
              pose=NS(pose=NS(position=NS(x=x,y=1.,z=0.),orientation=NS(x=0.,y=0.,z=.6,w=.8))))


class PlannerTest(unittest.TestCase):
    def test_motion_from_rotated_nonzero_origin(self):
        p = Planner(2.,.35,60.,False,0.)
        x,y,yaw = 123.6,-26.,math.pi/2
        speeds = []
        for step in range(300):
            v,w = feed(p,step,x,y,yaw)
            self.assertAlmostEqual(w,0.)
            self.assertTrue(0 <= v <= .35)
            y += PERIOD*v
            speeds.append(v)
            if p.result is not None:
                break
        self.assertEqual(p.result,0)
        self.assertAlmostEqual(y,-24.,delta=.03)
        self.assertEqual(speeds[0],0.)
        self.assertEqual(speeds[-1],0.)
        self.assertLess(speeds[-2],max(speeds))
        self.assertEqual(p.tick(55.,True),(0.,0.))

    def test_heading_wrap_and_cross_track(self):
        p = Planner(1.,.3,30.,False,0.)
        feed(p,0,yaw=math.pi)
        feed(p,1,yaw=math.pi)
        v,w = feed(p,2,-.01,-.04,-math.pi+.1)
        self.assertGreater(v,0.)
        self.assertLess(w,0.)
        self.assertLessEqual(abs(w),v*.55)

    def test_initial_pause_stale_or_skewed(self):
        p = Planner(2.,.3,30.,False,0.)
        p.update('clock',1_000_000_000,0.)
        p.update('odom',100,0.,Pose(0.,0.,0.))
        p.update('clock',1_000_000_000,.1)
        p.update('odom',200,.1,Pose(0.,0.,0.))
        self.assertEqual(p.tick(.15,True),(0.,0.))
        p.update('clock',1_010_000_000,.2)
        self.assertEqual(p.tick(.21,True),(0.,0.))
        self.assertIsNone(p.origin)
        p.tick(31.,True)
        self.assertEqual(p.result,1)

    def test_latched_stop(self):
        for failed in ('clock','odom','pause','reset','jump','skew','timeout','disconnect','invalid'):
            with self.subTest(failed=failed):
                p = Planner(2.,.3,30.,False,0.)
                feed(p,0)
                self.assertGreater(feed(p,1)[0],0.)
                t=.1
                if failed in ('clock','odom','pause'):
                    t=.41
                    # 重复时间戳无法刷新看门狗。
                    p.update('clock',50_000_000 if failed!='odom' else 200_000_000,.38)
                    p.update('odom',50_000_000 if failed!='clock' else 200_000_000,.38,Pose(0,0,0))
                elif failed=='reset':
                    p.update('clock',10,.1)
                elif failed=='jump':
                    feed(p,2,2.)
                elif failed=='skew':
                    p.update('clock',330_000_000,.1)
                elif failed=='timeout':
                    t=30.
                elif failed=='invalid':
                    feed(p,2,float('nan'))
                self.assertEqual(p.tick(t,failed!='disconnect'),(0.,0.))
                self.assertEqual(p.result,1)
                self.assertEqual(feed(p,12),(0.,0.))
                self.assertEqual(p.result,1)

    def test_cli_frames_and_values(self):
        self.assertAlmostEqual(Pose.read(odometry()).yaw,2*math.atan2(.6,.8))
        m=odometry()
        with self.assertRaises(ValueError):
            Pose.read(m,'map')
        m.header.frame_id='map'
        m.pose=m.pose.pose
        self.assertAlmostEqual(Pose.read(m,'map').yaw,2*math.atan2(.6,.8))
        msg=odometry()
        msg.child_frame_id='world'
        with self.assertRaises(ValueError):
            Pose.read(msg)
        with self.assertRaises(ValueError):
            Pose.read(odometry(float('inf')))
        msg=odometry()
        msg.pose.pose.orientation.w=0.
        with self.assertRaises(ValueError):
            Pose.read(msg)
        with self.assertRaises(ValueError):
            timestamp(NS(sec=2,nanosec=1_000_000_000))
        for option,value in [('--distance','-1'),('--speed','nan'),('--timeout','inf')]:
            with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                main(['car',option,value])

    def test_ros_topics_and_final_stop(self):
        class Twist:
            def __init__(self):
                self.linear,self.angular=NS(x=0.),NS(z=0.)

        class Clock:
            pass

        modules = {'geometry_msgs.msg':NS(Twist=Twist,PoseStamped=object), 'nav_msgs.msg':NS(Odometry=object),
                   'rclpy.qos':NS(QoSProfile=NS,ReliabilityPolicy=NS(BEST_EFFORT=1)),
                   'rosgraph_msgs.msg':NS(Clock=Clock)}
        from itertools import product
        for vehicle,source in product(('car','rover'),('map','odom')):
            for observe in (True,False):
                opts=NS(vehicle=vehicle,source=source,distance=2.,speed=.3,timeout=5.,observe_only=observe)
                node=Mock()
                pub=node.create_publisher.return_value
                pub.get_subscription_count.return_value=1
                elapsed=0.
                def step(node, timeout_sec):
                    nonlocal elapsed
                    elapsed+=timeout_sec
                    if elapsed>.18:
                        raise KeyboardInterrupt
                    clock=Clock()
                    clock.clock=NS(sec=3,nanosec=round(elapsed*1e9))
                    msg=odometry()
                    msg.header.stamp=clock.clock
                    if source=='map':
                        msg.pose=msg.pose.pose
                        msg.header.frame_id='map'
                    cb = node.create_subscription.call_args_list
                    cb[0].args[2](clock)
                    cb[1].args[2](msg)
                ros=NS(ok=lambda:True,spin_once=step)
                with patch.dict(sys.modules,modules),patch('tools.planner_demo.time',NS(
                        monotonic=lambda:elapsed,sleep=lambda _:None)):
                    self.assertEqual(run(node,ros,opts),0 if observe else 130)
                self.assertEqual([call.args[1] for call in node.create_subscription.call_args_list],
                                 ['/clock','/'+vehicle+('/odom' if source=='odom' else '/map_pose')])
                if observe:
                    node.create_publisher.assert_not_called()
                else:
                    node.create_publisher.assert_called_once_with(Twist,'/'+vehicle+'/cmd_vel',1)
                    speeds=[call.args[0].linear.x for call in pub.publish.call_args_list]
                    self.assertGreater(max(speeds),0.)
                    self.assertEqual(speeds[-3:],[0.,0.,0.])
