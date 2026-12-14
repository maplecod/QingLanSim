#!/usr/bin/env python3
"""固定翼 ROS 2 画面与两轴控制。先用 python3 run.py plane --ros 启动。"""
from __future__ import annotations
import math
import time


def main():
    import cv2
    import numpy as np
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Float64

    rclpy.init()
    node = rclpy.create_node('ql_gimbal_monitor')
    root, title = '/plane/gimbal/', 'Qinglan | Gimbal'
    labels = ('yaw','pitch')
    pubs = {k:node.create_publisher(Float64,root+k+'_cmd',1) for k in labels}
    measured, pending = {}, {}
    last = [None,0.]
    cv2.namedWindow(title,cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title,960,620)
    # 不在打开窗口时抢占控制。仅在用户拖动或按下复位后发送新目标。
    cv2.createTrackbar('Yaw +120',title,120,240,lambda _:None)
    cv2.createTrackbar('Pitch',title,0,90,lambda _:None)
    previous = [0,0]

    def joints(msg):
        for name,angle in zip(msg.name,msg.position):
            measured[name.split('::')[-1]] = math.degrees(angle)

    def frame(msg):
        enc = msg.encoding.lower()
        if enc not in ('rgb8','bgr8') or msg.step < msg.width*3 or len(msg.data)<msg.step*msg.height:
            node.get_logger().warning('需要 RGB8 或 BGR8 图像', throttle_duration_sec=3.)
            return
        rows = np.frombuffer(msg.data,dtype=np.uint8,count=msg.step*msg.height).reshape(msg.height,msg.step)
        rgb = rows[:,:msg.width*3].reshape(msg.height,msg.width,3)
        bgr = cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR) if enc=='rgb8' else rgb
        last[:] = [cv2.resize(bgr,(960,540),interpolation=cv2.INTER_AREA),time.monotonic()]

    node.create_subscription(Image,root+'image',frame,qos_profile_sensor_data)
    node.create_subscription(JointState,root+'joint_states',joints,qos_profile_sensor_data)
    print('水平条 120 对应正前方，越大越向左。俯仰条向右下俯。R 回正，V 正下视，Esc 退出。')
    try:
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        next_draw = 0.
        while rclpy.ok():
            executor.spin_once(timeout_sec=.006)
            if time.monotonic()<next_draw:
                continue
            next_draw = time.monotonic()+.033
            if cv2.getWindowProperty(title,cv2.WND_PROP_VISIBLE)<1:
                break
            target = [cv2.getTrackbarPos('Yaw +120',title)-120, cv2.getTrackbarPos('Pitch',title)]
            for axis,old,new in zip(labels,previous,target):
                if old!=new:
                    pending[axis]=new
            previous = target
            for axis in list(pending):
                if pubs[axis].get_subscription_count():
                    pubs[axis].publish(Float64(data=math.radians(pending.pop(axis))))
            view = last[0].copy() if last[0] is not None else np.zeros((540,960,3),np.uint8)
            status = '   '.join(f'{k} {measured.get("gimbal_"+k,float("nan")):+.1f} deg' for k in labels)
            if time.monotonic()-last[1]>1.:
                status += '     NO VIDEO'
            if pending:
                status += '     WAITING FOR BRIDGE'
            cv2.rectangle(view,(0,0),(960,38),(23,36,39),-1)
            cv2.putText(view,status,(16,25),cv2.FONT_HERSHEY_SIMPLEX,.58,(220,246,245),1,cv2.LINE_AA)
            cv2.imshow(title,view)
            key = cv2.waitKey(1) & 255
            if key in (27,ord('q')):
                break
            if key in (ord('r'),ord('v')):
                pitch = 90 if key==ord('v') else 0
                cv2.setTrackbarPos('Yaw +120',title,120)
                cv2.setTrackbarPos('Pitch',title,pitch)
                pending.update(yaw=0,pitch=pitch)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
