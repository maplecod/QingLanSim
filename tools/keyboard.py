#!/usr/bin/env python3
"""四款地面车辆仿真遥控器。单个按键同时表达前后与转向，支持终端自动重复。"""
import argparse
import math
from pathlib import Path
import sys
import time

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    sys.dont_write_bytecode = True

from fleet import motion, profiles

# 车辆横摆角速度为车速与曲率的乘积，倒车时左右方向相应改变。
KEYS = {'q':(1,1), 'w':(1,0), 'e':(1,-1), 'a':(-1,1), 's':(-1,0), 'd':(-1,-1)}


def velocity(key, vehicle, speed, radius, limits=None):
    limits = limits or motion.load(vehicle)
    if vehicle == 'rover' and key in ('j', 'l'):
        return 0., min(.6, limits.max_yaw(0.)) * (1 if key == 'j' else -1)
    direction, side = KEYS.get(key, (0, 0))
    p = limits.params
    v = max(-p['max_reverse'], min(p['max_linear'], direction * speed))
    return v, direction * side * min(abs(v) / radius, limits.max_yaw(v))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('vehicle', choices=motion.WHEELED, nargs='?', default='car')
    parser.add_argument('--config', type=Path, help='与启动器一致的车辆 TOML')
    parser.add_argument('--speed', type=float, default=.8, help='速度绝对值 m/s')
    parser.add_argument('--radius', type=float, default=None, help='转弯半径 m，轿车和越野车默认 8，其他默认 3')
    parser.add_argument('--ros1', action='store_true', help='使用 ROS Noetic 原生 rospy')
    args = parser.parse_args()
    if not sys.stdin.isatty() or sys.platform != 'linux':
        parser.error('请在 Ubuntu 交互终端运行')
    if args.radius is None:
        args.radius = 8. if args.vehicle in profiles.ROAD else 3.
    try:
        limits = motion.load(args.vehicle, args.config)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    limit = limits.params['max_linear']
    if not (.01 <= args.speed <= limit and math.isfinite(args.radius) and args.radius > 0):
        parser.error(f'速度范围 0.01～{limit:g} m/s，目标半径必须为正数')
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
    print({'rover':'差速车','car':'四轮巡检车','sedan':'轿车','offroad':'越野车'}.get(args.vehicle, args.vehicle), topic)
    v, w = velocity('q', args.vehicle, args.speed, args.radius, limits)
    radius = f'{v/w:.2f} m' if w else '只能直行'
    braking = v*v/(2*limits.params['max_deceleration'])
    print(f'前进 {v:g} m/s，转弯时的稳态半径 {radius}，理想制动距离 {braking:.1f} m，未计延迟和打滑。')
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
                command.linear.x,command.angular.z=velocity(key,args.vehicle,args.speed,args.radius,limits)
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
