"""双尺度标记的观测边界、状态失效与接口兼容。"""
from concurrent.futures import Future
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock,patch
import numpy as np

from tools.read_pad import PadReader,calibration,select_marker,quaternion,gray_image
from fleet.assemble import quad_pose_on_car
import run


def square(edge,cx=480.,cy=360.):
    return np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*(edge/2)+[cx,cy]


class PadMeasurements(unittest.TestCase):
    def test_pair(self):
        a,b=square(350),square(40)
        for corners,ids in (([a,b],[31,0]),([b,a],[0,31])):
            match=select_marker(corners,ids,960,720)
            self.assertEqual(match['marker_id'],31)
            self.assertTrue(np.allclose(match['center_px'],[480.,360.]))
        self.assertEqual(select_marker([b],[0],960,720)['side_m'],.064)
        self.assertIsNone(select_marker([a,b],[5,12],960,720))
        self.assertIsNone(select_marker([a,b],[31,31],960,720))
        self.assertIsNone(select_marker([a,square(40,420)],[31,0],960,720))
        self.assertIsNone(select_marker([a,square(200)],[31,0],960,720))
        for bad in (square(800),square(5),square(50)[::-1],square(float('nan'))):
            self.assertIsNone(select_marker([bad],[0],960,720))

    def test_perspective_center(self):
        p=np.array([[70,40],[130,40],[160,130],[40,130]])
        m=select_marker([p],[31],320,240)
        self.assertTrue(np.allclose(m['center_px'],[100,70]))

    def test_camera(self):
        img=NS(header=NS(frame_id='optical'),width=960,height=720)
        info=NS(header=NS(frame_id='optical'),width=960,height=720,k=[497,0,480,0,497,360,0,0,1],d=[])
        self.assertIsNone(calibration(None,img))
        self.assertEqual(calibration(info,img)[0][1,1],497)
        info.k[4]=float('nan')
        self.assertIsNone(calibration(info,img))
        info.k[4]=497
        info.width=123
        self.assertIsNone(calibration(info,img))
        info.width=960
        info.header.frame_id='wrong'
        self.assertIsNone(calibration(info,img))
        m=NS(encoding='mono8',height=2,width=2,step=4,data=bytes(range(8)))
        self.assertEqual(gray_image(m,None).tolist(),[[0,1],[4,5]])
        q=quaternion(np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]]))
        self.assertAlmostEqual(abs(q[0]),2**-.5)
        self.assertAlmostEqual(q[1],-q[0])

    def test_timeout(self):
        reader=PadReader.__new__(PadReader)
        reader.last_frame=5.
        reader.last_blank=None
        reader.timeout=.5
        reader.publish=Mock()
        late=Future()
        late.set_result({'marker_id':0})
        reader.pending=(5.1,NS(),late)
        with patch('tools.read_pad.time.monotonic',return_value=5.7):
            reader.poll()
            reader.poll()
        reader.publish.assert_called_once_with(None,None)
        self.assertIsNone(reader.pending)

    def test_zero_is_valid_id(self):
        reader=PadReader.__new__(PadReader)
        reader.node=Mock()
        reader.last_id=None
        reader.pubs={n:Mock() for n in ('qr','marker_id','visible','center_px','corners','pose','pose_valid')}
        reader.types=(NS,NS,NS,lambda:NS(polygon=NS(points=[])),NS,lambda:NS(point=NS()),
                      lambda:NS(pose=NS(position=NS(),orientation=NS())))
        data=select_marker([square(40)],[0],960,720)
        header=NS(frame_id='optical')
        reader.publish(header,data)
        def latest(name):
            return reader.pubs[name].publish.call_args[0][0]
        self.assertTrue(latest('visible').data)
        self.assertFalse(latest('pose_valid').data)
        self.assertEqual(latest('marker_id').data,0)
        self.assertEqual(latest('qr').data,'QL-PAD-01')
        data['pose']=dict(position_m=[0.,0.,.25],orientation_xyzw=[0.,1.,0.,0.])
        reader.publish(header,data)
        self.assertIs(latest('pose').header,header)
        self.assertTrue(latest('pose_valid').data)
        reader.publish(None,None)
        self.assertFalse(latest('pose_valid').data)
        self.assertFalse(latest('visible').data)
        self.assertEqual(latest('marker_id').data,-1)
        self.assertEqual(latest('corners').polygon.points,[])
        reader.pubs['pose'].publish.assert_called_once()

    def test_gazebo_distance(self):
        for distance in [.1,.2,1.,4.,15.]:
            pos=quad_pose_on_car((1,2,.015,0),'check',distance)
            self.assertAlmostEqual(pos[2]-.148-.8-.015,distance)
        for d in [0.,-1.,float('nan'),16.]:
            with self.assertRaises(ValueError):
                quad_pose_on_car((1,2,.015,0),'check',d)
        with patch('run.launch',return_value=0) as launch:
            self.assertEqual(run.main(['dock','--start','check','--pad-reader','--pad-distance','.2']),0)
            args=launch.call_args[0][0]
            self.assertEqual(args.pad_distance,.2)
            self.assertTrue(args.qr)
