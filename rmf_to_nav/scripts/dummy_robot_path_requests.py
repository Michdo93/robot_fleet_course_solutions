#! /usr/bin/env python3

import rclpy
from rclpy.node import Node

from rclpy.qos import ReliabilityPolicy, QoSProfile
from rclpy.executors import MultiThreadedExecutor

from rmf_fleet_msgs.msg import PathRequest, Location

from geometry_msgs.msg import PoseStamped, Vector3

import copy


class DummyRobotPathRequests(Node):

    def __init__(self):

        super().__init__('dummy_robot_path_requests_node')

        self.task_id = 0

        self.declare_parameter('robot_name', "robot_X")
        self.declare_parameter('fleet_name', "fleet_X")
        self.declare_parameter('level_name', "level_X")
        self.declare_parameter('timer_period', 0.1)
        self.getting_params()

        self.init_publishers()

        self.timer = self.create_timer(
            self.timer_period,
            self.timer_callback)

        self.publish_waypoints()

    def getting_params(self):

        self.robot_name = self.get_parameter(
            'robot_name').get_parameter_value().string_value

        self.get_logger().info("############### robot_name ==="+str(self.robot_name))

        self.fleet_name = self.get_parameter(
            'fleet_name').get_parameter_value().string_value

        self.get_logger().info("############### fleet_name ==="+str(self.fleet_name))

        self.level_name = self.get_parameter(
            'level_name').get_parameter_value().string_value

        self.get_logger().info("############### level_name ==="+str(self.level_name))

        self.timer_period = self.get_parameter(
            'timer_period').get_parameter_value().double_value

        self.get_logger().info("############### timer_period ==="+str(self.timer_period))

    def init_publishers(self):

        robot_request_topic = "/robot_path_requests"
        self.robot_state_msg_pub = self.create_publisher(
            PathRequest, robot_request_topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def publish_new_request(self, position_array, time_array):
        """
        ### rmf_fleet_msgs/msg/PathRequest

        string fleet_name
        string robot_name
        Location[] path

        # task_id must be copied into future RobotState messages
        string task_id

        #### rmf_fleet_msgs/msg/Location

        builtin_interfaces/Time t
                int32 sec
                uint32 nanosec
        float32 x
        float32 y
        float32 yaw

        bool obey_approach_speed_limit false
        # Speed limit of the lane leading to this waypoint in m/s
        float32 approach_speed_limit

        string level_name
        uint64 index

        """
        new_req_msg = PathRequest()

        new_req_msg.fleet_name = self.fleet_name
        new_req_msg.robot_name = self.robot_name
        new_req_msg.task_id = str(self.task_id)

        base_time_sec = self.get_clock().now().to_msg().sec
        base_time_nsec = self.get_clock().now().to_msg().nanosec

        i = 0
        assert len(time_array) == len(
            position_array), "Time and pose arrays length dont match"

        self.get_logger().info("INPUT position_array="+str(position_array))
        self.get_logger().info("INPUT time_array="+str(time_array))

        for position_value in position_array:

            new_location = Location()
            new_location.t.sec = base_time_sec
            new_location.t.sec += time_array[i]
            new_location.t.nanosec = base_time_nsec
            new_location.x = position_value.x
            new_location.y = position_value.y
            new_location.yaw = position_value.z
            new_location.obey_approach_speed_limit = False
            new_location.approach_speed_limit = 0.0
            new_location.level_name = self.level_name
            new_location.index = 0

            new_req_msg.path.append(new_location)

            i += 1

        self.robot_state_msg_pub.publish(new_req_msg)

    def timer_callback(self):
        self.publish_waypoints()

    def publish_waypoints(self):
        self.get_logger().info("PUBLISHING NEW ROBOT_PATH_REQUEST...")
        p1 = Vector3()
        p1.x = 8.1
        p1.y = -9.9
        p1.z = -1.6

        p2 = Vector3()
        p2.x = 8.1
        p2.y = -9.9
        p2.z = 0.0

        p3 = Vector3()
        p3.x = 10.6
        p3.y = -9.9
        p3.z = 0.0

        t1 = 0
        t2 = 3
        t3 = 6

        position_array = [p1, p2, p3]
        time_array = [t1, t2, t3]
        self.task_id += 1
        self.publish_new_request(position_array, time_array)
        self.get_logger().info("PUBLISHING NEW ROBOT_PATH_REQUEST...DONE")


def main(args=None):
    rclpy.init(args=args)
    try:
        rmf_to_nav_node = DummyRobotPathRequests()

        num_threads = 1
        executor = MultiThreadedExecutor(num_threads=num_threads)
        executor.add_node(rmf_to_nav_node)

        try:
            executor.spin()
        finally:
            executor.shutdown()
            rmf_to_nav_node.destroy_node()

    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
