#! /usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Pose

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


class NavToPoseClient(Node):

    def __init__(self, name="barista_1"):
        super().__init__('nav_to_pose_action_client')

        self.robot_name = name
        action_server_name = "/"+self.robot_name+"/navigate_to_pose"
        self._action_client = ActionClient(
            self, NavigateToPose, action_server_name)

        self.get_logger().info('Client ready...')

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

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

        self.get_logger().info('Send Goal Done...')

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Result: {0}'.format(result))
        rclpy.shutdown()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(
            'Received feedback: {0}'.format(feedback.current_pose.pose.position))


def main(args=None):
    rclpy.init(args=args)

    action_client = NavToPoseClient()

    new_pose = Pose()

    # p_x = 11.45
    # p_y = -9.72
    p_x = 9.10
    p_y = -11.00
    new_pose.position.x = p_x
    new_pose.position.y = p_y
    action_client.send_goal(new_pose)

    rclpy.spin(action_client)


if __name__ == '__main__':
    main()
