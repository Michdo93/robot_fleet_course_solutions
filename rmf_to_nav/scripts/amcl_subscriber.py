#! /usr/bin/env python3

from tf_transformations import euler_from_quaternion, quaternion_from_euler
from rclpy.qos import ReliabilityPolicy, QoSProfile, HistoryPolicy, DurabilityPolicy

from rmf_fleet_msgs.msg import Location
import rclpy
from rclpy.node import Node


from geometry_msgs.msg import PoseStamped, Pose
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup


class AmclPoseSubs(Node):

    def __init__(self, name="barista_1"):
        super().__init__('nav_to_pose_amcl_pose_cli')

        self.robot_name = name
        self.current_level_name = "L1"
        self.current_obey_approach_speed_limit = False
        self.current_approach_speed_limit = 0.0

        self.init_subscribers()

        self.get_logger().info('Client ready...')

    def init_subscribers(self):

        self.group_amcl = MutuallyExclusiveCallbackGroup()

        amcl_pose_topic = "/" + self.robot_name + "/amcl_pose"

        # qos_obj = QoSProfile(depth=1,
        #                      reliability=ReliabilityPolicy.RELIABLE,
        #                      history=HistoryPolicy.KEEP_LAST,
        #                      durability=DurabilityPolicy.TRANSIENT_LOCAL
        #                      )

        qos_obj = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(
            PoseWithCovarianceStamped,
            amcl_pose_topic,
            self.amcl_pose_listener_callback,
            qos_obj,
            callback_group=self.group_amcl)
        self.get_logger().info("Create sub for amcl ="+str(amcl_pose_topic))

    def amcl_pose_listener_callback(self, msg):
        self.current_location = self.pose_to_location(msg.pose.pose)
        self.get_logger().info("Updated Robot POSE ="+str(self.current_location))

    def pose_to_location(self, in_pose):
        out_location = Location()

        out_location.x = in_pose.position.x
        out_location.y = in_pose.position.y

        q = (in_pose.orientation.x, in_pose.orientation.y,
             in_pose.orientation.z, in_pose.orientation.w)

        # Input has to be a tuple of floats
        roll, pitch, yaw = euler_from_quaternion(q)
        out_location.yaw = yaw

        out_location.obey_approach_speed_limit = self.current_obey_approach_speed_limit
        out_location.approach_speed_limit = self.current_approach_speed_limit
        out_location.level_name = self.current_level_name

        self.get_logger().info("DONE conversion >>>>>>>>>><")

        return out_location


def main(args=None):
    rclpy.init(args=args)
    try:
        amcl_pose_cli = AmclPoseSubs()

        num_threads = 1
        executor = MultiThreadedExecutor(num_threads=num_threads)
        executor.add_node(amcl_pose_cli)

        try:
            executor.spin()
        finally:
            executor.shutdown()
            amcl_pose_cli.destroy_node()

    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
