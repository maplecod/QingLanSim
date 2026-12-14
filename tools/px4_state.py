#!/usr/bin/env python3
"""最小共用算法示例。由 px4_io.py 启动，仅从 PX4 估计速度计算水平地速。"""
import math


def ground_speed(position):
    if not position.v_xy_valid or not all(map(math.isfinite, (position.vx, position.vy))):
        return None
    return math.hypot(position.vx, position.vy)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from px4_msgs.msg import VehicleLocalPosition

    rclpy.init()
    node = rclpy.create_node("qinglan_ground_speed")
    last = None

    def receive(msg):
        nonlocal last
        if last is not None and 0 <= msg.timestamp - last < 500_000:
            return
        last = msg.timestamp
        speed = ground_speed(msg)
        node.get_logger().info("水平速度无效" if speed is None else f"水平地速 {speed:.2f} m/s")

    try:
        node.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position",
                                 receive, qos_profile_sensor_data)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
