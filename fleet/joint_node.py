"""ROS 2 具名关节目标转为 Gazebo 的单关节伺服输入，反馈由物理关节提供。"""
import os
import sys
from .articulation import axis_rotation, joint_table, update_targets


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    kind = sys.argv[1]
    table = joint_table(kind)
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    node = rclpy.create_node("ql_" + kind + "_joints")
    base = "/" + kind
    frames = TransformBroadcaster(node)
    actuator = {j["name"]: node.create_publisher(Float64, base + "/actuator/" + j["name"], 1)
                for j in table}
    desired = {name: 0.0 for name in actuator}
    hold_path = os.getenv('QL_JOINT_HOLD')

    def command(msg):
        nonlocal desired
        # 暂停期间仍消费消息，丢弃新的关节目标，恢复时保留暂停前的姿态。
        if hold_path and os.path.exists(hold_path):
            return
        try:
            desired = update_targets(table, desired, msg.name, msg.position)
        except (TypeError, ValueError) as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=2.)

    def pulse():
        # 保留未更新的关节目标。控制器的输出受力矩限幅，关节本身另有限速。
        for name, pub in actuator.items():
            pub.publish(Float64(data=desired[name]))

    def feedback(msg):
        pos = {name.rsplit("::", 1)[-1]: angle for name, angle in zip(msg.name, msg.position)}
        batch = []
        for row in table:
            if row["name"] not in pos:
                continue
            t = TransformStamped()
            t.header.stamp, t.header.frame_id = msg.header.stamp, row["parent"]
            t.child_frame_id = row["child"]
            p, q = t.transform.translation, t.transform.rotation
            p.x, p.y, p.z = row["xyz"]
            try:
                q.x, q.y, q.z, q.w = axis_rotation(row["axis"], pos[row["name"]])
            except ValueError:
                continue
            batch.append(t)
        if batch:
            frames.sendTransform(batch)

    node.create_subscription(JointState, base + "/joint_targets", command, 1)
    node.create_subscription(JointState, base + "/joint_states", feedback, qos_profile_sensor_data)
    node.create_timer(.02, pulse)
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
