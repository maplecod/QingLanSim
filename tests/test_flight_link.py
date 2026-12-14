"""Gazebo→Isaac 镜像协议测试。无需 Gazebo、OpenUSD、Isaac 或飞控。"""
from contextlib import nullcontext
import json
import math
import socket
from types import SimpleNamespace as NS
import unittest

from fleet.assemble import vehicle_model
from fleet.profiles import NEW
from isaac import flight_link as link


def pose(child, parent, x=0., sec=9):
    return NS(name=child,
              header=NS(stamp=NS(sec=sec,nsec=1100),
                        data=[NS(key='child_frame_id',value=[child]),NS(key='frame_id',value=[parent])]),
              position=NS(x=x,y=0.,z=.5),orientation=NS(x=0.,y=0.,z=0.,w=1.))


def sample(names):
    model=names[0]
    # Pose_V 本身可无时间戳。PosePublisher 在每条 pose 的头里写时间与父子名。
    return NS(pose=[pose(model,'aerial',125.)]+[pose(model+'::'+n,model,.05) for n in names[1:]])


class TestFlightLink(unittest.TestCase):
    def test_ground_models_are_not_mirrored(self):
        for kind in NEW:
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                link.model_names(kind)

    def test_pose_publisher_modules(self):
        for kind in ('quad','plane'):
            m=vehicle_model(kind)
            p=m.find("plugin[@name='gz::sim::systems::PosePublisher']")
            self.assertIsNotNone(p)
            for key in ('use_pose_vector_msg','publish_model_pose','publish_link_pose'):
                self.assertEqual(p.findtext(key),'true')
            self.assertEqual(p.findtext('static_publisher'),'false')
            names=link.model_names(kind)
            self.assertEqual(set(names[1:]),{e.get('name') for e in m.findall('link')})
            self.assertEqual(set(link.pose_frame(sample(names),names)[1]),set(names))

    def test_protect_parent_and_relative_links(self):
        names=link.model_names('plane')
        msg=sample(names)
        msg.pose.extend([pose('ql_car::base_link','ql_car',370.),pose('base_link','other',99.)])
        msg.pose.reverse()
        stamp,frame=link.pose_frame(msg,names)
        self.assertEqual(stamp,9_000_001_100)
        self.assertEqual(frame['ql_plane'][0],125.)
        self.assertEqual(frame['base_link'][0],.05)
        self.assertEqual(frame['gimbal_pitch_link'][0],.05)
        self.assertEqual(frame['gimbal_yaw_link'][0],.05)
        self.assertNotIn('ql_car',frame)

    def test_invalid_mixed_or_missing_frame(self):
        names=link.model_names('quad')
        for extra in (pose('ql_car::base_link','ql_car'),pose('base_link',''),
                      pose('ql_quad::base_link','other'),pose('ql_quad::base_link','ql_quad',sec=8),
                      pose('ql_quad::base_link','ql_quad',x=math.nan)):
            msg=sample(names)
            msg.pose[1]=extra
            with self.assertRaises(ValueError):
                link.pose_frame(msg,names)
        msg=sample(names)
        msg.pose.append(msg.pose[1])
        with self.assertRaises(ValueError):
            link.pose_frame(msg,names)

    def test_checked_packet(self):
        names=link.model_names('quad')
        data=link.packet(sample(names),names)
        self.assertLess(len(data),65507)
        self.assertEqual(link.decode(data,names)[1],9_000_001_100)
        with self.assertRaises(ValueError):
            link.decode(data,link.model_names('plane'))
        packet=json.loads(data)
        packet[4]['base_link']=[0.]*7
        with self.assertRaises(ValueError):
            link.decode(json.dumps(packet),names)
        packet[4]['../unrelated']=[0.,0.,0.,0.,0.,0.,1.]
        with self.assertRaises(ValueError):
            link.decode(json.dumps(packet),names)

    def test_receive_latest_and_handle_reset(self):
        # 环回数据报，不接入外部进程，模拟 Gazebo 暂停、乱序、仿真时间归零。
        mirror=link.Mirror.__new__(link.Mirror)
        mirror.names=names=link.model_names('plane')
        mirror.seq=-1
        calls=[]
        mirror._apply=calls.append
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as receiver, \
             socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as tx:
            receiver.bind((link.LOCAL,0))
            receiver.setblocking(False)
            mirror.sock=receiver
            target=receiver.getsockname()
            packet=json.loads(link.packet(sample(names),names))
            for seq in (14,16,15):
                packet[2]=seq
                packet[3]=seq*10**9
                tx.sendto(json.dumps(packet).encode(),target)
            tx.sendto(b'broken',target)
            self.assertEqual(mirror.tick(),16.)
            self.assertIsNone(mirror.tick())
            self.assertEqual(len(calls),1)
            packet[2],packet[3]=17,0
            tx.sendto(json.dumps(packet).encode(),target)
            self.assertEqual(mirror.tick(),0.)
            self.assertEqual(len(calls),2)
            mirror.close()

    def test_model_and_gimbal_not_composed_twice(self):
        class Transform:
            def __init__(self,*args):pass
            def SetRotate(self,value):self.rotation=value
            def SetTranslateOnly(self,value):self.position=value
        mirror=link.Mirror.__new__(link.Mirror)
        mirror.Usd=NS(EditContext=lambda *_:nullcontext())
        mirror.stage=NS(GetSessionLayer=lambda:object())
        mirror.Gf=NS(Matrix4d=Transform,Quatd=lambda *a:a,Vec3d=lambda *a:a)
        values={'ql_plane':(100.,0.,0.,0.,0.,0.,1.),
                'gimbal_pitch_link':(.186,0.,-.120,0.,.6,0.,.8)}
        packets=[]
        mirror.ops={k:NS(Set=packets.append) for k in values}
        mirror._apply(values)
        self.assertEqual(packets[0].position[0],100.)
        self.assertEqual(packets[1].position[0],.186)
        self.assertEqual(packets[1].rotation,(.8,0.,.6,0.))
