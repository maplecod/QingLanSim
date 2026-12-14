"""驾驶与传感器分进程运行，避免相机处理占用控制回调。"""
from pathlib import Path
import time,json,sys
from .controller import Controller,Target,CHANNELS
from qinglan_io.channels import velocity

def main():
    import rclpy
    from rclpy.clock import Clock,ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64
    from nav_msgs.msg import Odometry
    cfg=json.loads(Path(sys.argv[1]).read_text(encoding='utf8'))
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('ql_car_controller')
    ctrl=Controller(cfg['vehicle'])
    prefix='/'+cfg['vehicle'].get('kind','car')
    pubs=[node.create_publisher(Float64,prefix+'/actuator/'+n,1) for n in CHANNELS]
    def publish(goal):
        for endpoint,val in zip(pubs,goal.outputs()):endpoint.publish(Float64(data=float(val)))
    def on_cmd(m):
        ctrl.command(m.linear.x,m.angular.z,time.monotonic())
    def on_odom(m):
        t=m.header.stamp
        # Gazebo OdometryPublisher 的 twist 是车体系量，几何参考为后轴中心地面投影。
        v=m.twist.twist
        out=ctrl.feedback(v.linear.x,v.angular.z,t.sec+t.nanosec*1e-9,time.monotonic())
        publish(out)
    node.create_subscription(Twist,velocity(prefix[1:]).topic,on_cmd,1)
    node.create_subscription(Odometry,prefix+'/odom',on_odom,qos_profile_sensor_data)
    def watchdog():
        now=time.monotonic()
        if ctrl.stale(now):publish(ctrl.tick(now))
    node.create_timer(.025,watchdog,clock=Clock(clock_type=ClockType.STEADY_TIME))
    node.get_logger().info(f'阿克曼控制器已启动，等待 {prefix}/odom 与 {prefix}/cmd_vel')
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if rclpy.ok():publish(Target())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
