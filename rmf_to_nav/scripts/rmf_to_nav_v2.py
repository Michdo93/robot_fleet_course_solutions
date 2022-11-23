#! /usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Pose, Quaternion
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup


from sensor_msgs.msg import BatteryState
from rmf_fleet_msgs.msg import PathRequest

from rclpy.qos import ReliabilityPolicy, QoSProfile

from tf_transformations import quaternion_from_euler

"""
NavigateToPose.action

# Error codes
# Note: The expected priority order of the errors should match the message order
uint16 NONE=0

#goal definition
geometry_msgs/PoseStamped pose
string behavior_tree
---
#result definition
std_msgs/Empty result
uint16 error_code
---
#feedback definition
geometry_msgs/PoseStamped current_pose
builtin_interfaces/Duration navigation_time
builtin_interfaces/Duration estimated_time_remaining
int16 number_of_recoveries
float32 distance_remaining
"""


class RmfToNav(Node):

    def __init__(self, name="barista_1", timer_period=0.1):
        super().__init__('nav_to_pose_action_client')

        self.moving_to_waypoint = False
        self.pos1 = True
        self.robot_path_request_list = []

        # Load parameters
        self.declare_parameter('robot_name', "robot_X")
        self.declare_parameter('fleet_name', "fleet_X")
        self.getting_params()

        action_server_name = "/"+self.robot_name+"/navigate_to_pose"
        self._action_client = ActionClient(
            self, NavigateToPose, action_server_name)

        self.group3 = MutuallyExclusiveCallbackGroup()
        self._timer_period = timer_period
        self.timer = self.create_timer(
            self._timer_period,
            self.timer_callback,
            callback_group=self.group3)

        self.init_subscribers()

        self.get_logger().info('Client ready...')

    def getting_params(self):

        self.robot_name = self.get_parameter(
            'robot_name').get_parameter_value().string_value

        self.get_logger().info("############### robot_name ==="+str(self.robot_name))

        self.fleet_name = self.get_parameter(
            'fleet_name').get_parameter_value().string_value

        self.get_logger().info("############### fleet_name ==="+str(self.fleet_name))

    def init_subscribers(self):

        self.group1 = MutuallyExclusiveCallbackGroup()
        self.group2 = MutuallyExclusiveCallbackGroup()

        # Init Subscribers
        battery_state_topic = "/" + self.robot_name + "/" + 'battery_state'
        self.create_subscription(
            BatteryState,
            battery_state_topic,
            self.bat_state_listener_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=self.group1)

        robot_request_topic = "/robot_path_requests"
        self.create_subscription(
            PathRequest,
            robot_request_topic,
            self.robot_req_listener_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self.group2)

    def robot_req_listener_callback(self, msg):
        self.get_logger().info("Evaluating if Request if for us " +
                               str(self.fleet_name)+","+self.robot_name)

        if msg.fleet_name == self.fleet_name and msg.robot_name == self.robot_name:
            self.get_logger().info("I received New Robot Path Request: "+str(msg.path))
            self.robot_path_request_list = msg.path
            self.get_logger().info("NEW WAYPOINTS TO FOLLOW RECIEVED!")
        else:
            self.get_logger().info("Robot Request not for this robot")
            self.get_logger().info("msg.fleet_name="+str(msg.fleet_name) +
                                   "//"+"self.fleet_name="+str(self.fleet_name))
            self.get_logger().info("msg.robot_name="+str(msg.robot_name) +
                                   "//"+"self.robot_name="+str(self.robot_name))

    def bat_state_listener_callback(self, msg):
        self.get_logger().debug('I received as Battery State: "%s"' % str(msg.percentage))

    def send_goal(self, new_pose):
        self.get_logger().info('Send Goal Start...')

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose = new_pose

        self.get_logger().info('Waiting for server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Waiting for server...DONE')

        self.moving_to_waypoint = True

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

        self.get_logger().info('Send Goal Done...')

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.moving_to_waypoint = False
            return

        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Result: {0}'.format(result))
        self.moving_to_waypoint = False

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        # self.get_logger().info(
        #     'Received feedback: {0}'.format(feedback.current_pose.pose.position))

    def timer_callback(self):

        # And if we are currently processing one
        if not self.moving_to_waypoint:
            # We check if we have waypoints to be sent
            if len(self.robot_path_request_list) > 0:
                # We send the next waypoint, an dremove it from the list
                new_pose = Pose()
                new_location = self.robot_path_request_list.pop(0)
                new_pose.position.x = new_location.x
                new_pose.position.y = new_location.y

                new_pose.orientation = self.yaw_to_quat_msg(new_location.yaw)
                self.get_logger().info("SENDING WAYPOINT...")
                self.send_goal(new_pose)
            else:
                self.get_logger().info("NO WAYPOINTS...")
        else:
            self.get_logger().info("WAITING FOR GOAL TO BE REACHED....")

    def yaw_to_quat_msg(self, yaw):
        quaternion_v = quaternion_from_euler(0, 0, yaw)
        q_msg = Quaternion()
        q_msg.x = quaternion_v[0]
        q_msg.y = quaternion_v[1]
        q_msg.z = quaternion_v[2]
        q_msg.w = quaternion_v[3]
        return q_msg


def main(args=None):
    rclpy.init(args=args)
    try:
        action_client = RmfToNav()

        num_threads = 4
        executor = MultiThreadedExecutor(num_threads=num_threads)
        executor.add_node(action_client)

        try:
            executor.spin()
        finally:
            executor.shutdown()
            action_client.destroy_node()

    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
