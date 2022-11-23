#! /usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from rclpy.qos import ReliabilityPolicy, QoSProfile
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup

from rmf_fleet_msgs.msg import RobotState
from rmf_fleet_msgs.msg import PathRequest

from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Pose


class RmfToNav(Node):

    def __init__(self, timer_period=1.0):

        super().__init__('rmf_to_nav_node')

        self.pos1 = True

        self.declare_parameter('robot_name', "robot_X")
        self.declare_parameter('fleet_name', "fleet_X")
        self.getting_params()

        self.group1 = ReentrantCallbackGroup()
        self.group2 = ReentrantCallbackGroup()
        self.group3 = MutuallyExclusiveCallbackGroup()

        # self.init_subscribers()

        # self.init_publishers()

        self.init_action_clients()

        self._timer_period = timer_period
        self.timer = self.create_timer(
            self._timer_period,
            self.timer_callback,
            callback_group=self.group3)

    def init_subscribers(self):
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

    def init_publishers(self):
        self.robot_state_msg = RobotState()

        name_robot_state_topic = "/robot_state"
        self.robot_state_msg_pub = self.create_publisher(
            RobotState, name_robot_state_topic, 1)

    def init_action_clients(self):

        self.moving_to_waypoint = False

        self.robot_current_pose = PoseStamped()

        self.action_server_name = "/"+self.robot_name+"/navigate_to_pose"
        self._action_client = ActionClient(
            self, NavigateToPose, self.action_server_name)

        self.get_logger().info('Waiting for server.. "%s"' %
                               str(self.action_server_name))
        self._action_client.wait_for_server()
        self.get_logger().info('Found server.. "%s"' % str(self.action_server_name))

    def send_nav_to_pose(self, new_pose):

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.pose = new_pose

        self.get_logger().info('Waiting for server.. "%s"' %
                               str(self.action_server_name))
        self._action_client.wait_for_server()
        self.get_logger().info('Found server.. "%s"' % str(self.action_server_name))

        self.get_logger().info("Sending NAV POSE")
        self.moving_to_waypoint = True

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected :(')
            self.moving_to_waypoint = False
            return

        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(
            'GOAL REACHED >>>>>>>> Result: {0}'.format(result.status))
        self.moving_to_waypoint = False

    def feedback_callback(self, feedback_msg):
        self.robot_current_pose = feedback_msg.feedback.current_pose
        #self.get_logger().info("FeedBACK POSE==>"+str(self.robot_current_pose))

    def robot_req_listener_callback(self, msg):
        self.get_logger().info("Evaluating if Request if for us " +
                               str(self.fleet_name)+","+self.robot_name)

        if msg.fleet_name == self.fleet_name and msg.robot_name == self.robot_name:
            self.get_logger().info("I received New Robot Path Request: "+str(msg))
        else:
            self.get_logger().info("Robot Request not for this robot")

    def bat_state_listener_callback(self, msg):
        self.get_logger().debug('I received as Battery State: "%s"' % str(msg))

    def getting_params(self):

        self.robot_name = self.get_parameter(
            'robot_name').get_parameter_value().string_value

        self.get_logger().info("############### robot_name ==="+str(self.robot_name))

        self.fleet_name = self.get_parameter(
            'fleet_name').get_parameter_value().string_value

        self.get_logger().info("############### fleet_name ==="+str(self.fleet_name))

    def timer_callback_automatic(self):
        self.get_logger().info("TIMER CALLBACK...")
        new_pose = Pose()
        p_x = 0.0
        p_y = 0.0
        if self.pos1:
            p_x = 11.45
            p_y = -9.72
            self.pos1 = False
        else:
            p_x = 9.10
            p_y = -11.00
            self.pos1 = True

        new_pose.position.x = p_x
        new_pose.position.y = p_y
        self.send_nav_to_pose(new_pose)

    def timer_callback(self):
        self.get_logger().info("TIMER CALLBACK WAIT...")

        if not self.moving_to_waypoint:
            new_pose = Pose()
            p_x = 0.0
            p_y = 0.0

            if self.pos1:
                p_x = 11.45
                p_y = -9.72
                self.pos1 = False
            else:
                p_x = 9.10
                p_y = -11.00
                self.pos1 = True

            new_pose.position.x = p_x
            new_pose.position.y = p_y
            self.send_nav_to_pose(new_pose)
        else:
            self.get_logger().info("MOVING TO A WAYPOINT...")


def main(args=None):
    rclpy.init(args=args)
    try:
        rmf_to_nav_node = RmfToNav()

        num_threads = 4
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
