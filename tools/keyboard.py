#!/usr/bin/env python3
"""四轮车与双轮差速车仿真遥控器。单个按键同时表达前后与转向，支持终端自动重复。"""
import argparse
import math
import sys
import time

# 车辆横摆角速度为车速与曲率的乘积，倒车时左右方向相应改变。
KEYS = {'q':(1,1), 'w':(1,0), 'e':(1,-1), 'a':(-1,1), 's':(-1,0), 'd':(-1,-1)}


def velocity(key, vehicle, speed, radius):
    if vehicle == 'rover' and key in ('j','l'):
        return 0., .6 if key=='j' else -.6
    direction,side=KEYS.get(key,(0,0))
    return direction*speed,direction*speed*side/radius


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('vehicle', choices=('car','rover'), nargs='?', default='car')
    parser.add_argument('--speed', type=float, default=.8, help='速度绝对值 m/s')
    parser.add_argument('--radius', type=float, default=3., help='请求的转弯半径 m')
    parser.add_argument('--ros1', action='store_true', help='使用 ROS Noetic 原生 rospy')
    args = parser.parse_args()
    if not sys.stdin.isatty() or sys.platform != 'linux':
        parser.error('请在 Ubuntu 交互终端运行')
    limit,minimum=(1.5,.3) if args.vehicle=='rover' else (3.,1.38)
    if not (.01 <= args.speed <= limit and math.isfinite(args.radius) and args.radius >= minimum):
        parser.error(f'速度范围 0.01～{limit} m/s，半径至少为 {minimum} m')
    import select
    import termios
    import tty
    from geometry_msgs.msg import Twist
    topic='/'+args.vehicle+'/cmd_vel'
    node_name='ql_'+args.vehicle+'_keyboard'
    if args.ros1:
        import rospy
        rospy.init_node(node_name)
        if (not rospy.get_param('/use_sim_time', False) or
                rospy.get_param('/qinglan/classic_kind', '') not in
                ([args.vehicle, 'dock'] if args.vehicle=='car' else [args.vehicle])):
            parser.error('请先启动对应的青岚 Classic 仿真车辆')
        pub = rospy.Publisher(topic, Twist, queue_size=1)
        def running():
            return not rospy.is_shutdown()
    else:
        import rclpy
        rclpy.init(args=[])
        node = rclpy.create_node(node_name)
        pub = node.create_publisher(Twist, topic, 1)
        running = rclpy.ok
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    print('青岚双轮车' if args.vehicle=='rover' else '青岚四轮车', topic)
    if args.vehicle=='rover':print('J / L  原地左转、原地右转')
    print('Q / W / E  左转前进、直行、右转前进')
    print('A / S / D  左打方向倒车、直退、右打方向倒车')
    print('按住按键连续驾驶，末次按键 0.30 s 后归零。空格发零速，X 退出。')
    last, command = -1., Twist()
    try:
        tty.setcbreak(fd)
        while running():
            t = time.monotonic()
            if select.select([sys.stdin],[],[],0)[0]:
                key = sys.stdin.read(1).lower()
                if key in ('x','\x1b',''):
                    break
                last = t
                command.linear.x,command.angular.z=velocity(key,args.vehicle,args.speed,args.radius)
            if t-last > .30:
                command = Twist()
            pub.publish(command)
            if not args.ros1:
                rclpy.spin_once(node, timeout_sec=0.)
            time.sleep(.04)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd,termios.TCSADRAIN,saved)
        if running():
            for _ in range(3):
                pub.publish(Twist())
                time.sleep(.04)
        if args.ros1:
            pub.unregister()
        else:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
