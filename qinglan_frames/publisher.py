"""将两端共用的地图位姿和坐标变换发布为 ROS 2 消息。"""
from .catalog import offset
from qinglan_io.channels import map_pose
# 保留旧的导入路径，纯数值调用方可以直接导入 geometry。
from .geometry import (
    IDENTITY, checked_pose, from_spawn, in_map, map_to_odom, quaternion_product, rotate,
)


def assign(p,q,values):
    p.x,p.y,p.z,q.x,q.y,q.z,q.w=map(float,values)


class MapPublisher:
    def __init__(self,node,scene,kinds,broadcast_tf=True):
        from geometry_msgs.msg import PoseStamped,TransformStamped
        from tf2_msgs.msg import TFMessage
        self.origin=offset(scene)
        self.Pose=PoseStamped
        self.Transform=TransformStamped
        self.TF=TFMessage
        self.broadcast_tf=broadcast_tf
        self.poses={kind:node.create_publisher(PoseStamped,map_pose(kind).topic,5) for kind in kinds}
        self.tf=node.create_publisher(TFMessage,'/tf',10)

    def transform(self,stamp,parent,child,pose):
        msg=self.Transform()
        msg.header.stamp=stamp
        msg.header.frame_id=parent
        msg.child_frame_id=child
        assign(msg.transform.translation,msg.transform.rotation,pose)
        return msg

    def publish_alignment(self,stamp,world_pose,odom_pose):
        if self.broadcast_tf:
            transform=map_to_odom(in_map(self.origin,world_pose),odom_pose)
            self.tf.publish(self.TF(transforms=[self.transform(stamp,'map','odom',transform)]))

    def publish_body(self, stamp, odom_pose):
        # 不广播 map 对齐时，里程计与机体之间的变换仍由本地控制和感知使用。
        self.tf.publish(self.TF(transforms=[self.transform(stamp, 'odom', 'base_link', odom_pose)]))

    def publish_world(self,kind,stamp,world_pose,odom_pose=None):
        pose=checked_pose(world_pose)
        msg=self.Pose()
        msg.header.stamp=stamp
        msg.header.frame_id='map'
        assign(msg.pose.position,msg.pose.orientation,in_map(self.origin,pose))
        self.poses[kind].publish(msg)
        if kind in ('quad','plane'):
            # 保留传感器原有 world 根。只在统一接口中发布一次飞行器动态变换。
            frames=[self.transform(stamp,'world','ql_'+kind+'/base_link',pose)]
            if odom_pose is not None:
                # 仅作仿真对照。base_link 保持唯一父节点，不改变 PX4 估计器。
                frames.append(self.transform(stamp, 'world', f'ql_{kind}/sim_odom',
                                             map_to_odom(pose, odom_pose)))
            if self.broadcast_tf:
                frames.insert(0,self.transform(stamp,'map','world',(*self.origin,*IDENTITY)))
            self.tf.publish(self.TF(transforms=frames))
        elif odom_pose is not None:
            self.publish_alignment(stamp,pose,odom_pose)
