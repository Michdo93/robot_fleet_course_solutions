#! /usr/bin/env python3

import rclpy
# import the ROS2 python libraries
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, QoSProfile

from rmf_dispenser_msgs.msg import DispenserState
from rmf_dispenser_msgs.msg import DispenserResult
from rmf_dispenser_msgs.msg import DispenserRequest

import time

from std_msgs.msg import String

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from rclpy.action import ActionClient
from panda_action_msgs.action import PandaMove
from geometry_msgs.msg import Pose

from object_teleport_msgs.srv import ObjectTeleport


class PandaArmClient(Node):

    def __init__(self):
        super().__init__('panda_arm_action_client')
        self._action_client = ActionClient(self, PandaMove, 'panda_arm_as')

        self.get_logger().info('PandaArmClient Initialised...')


class PandaRobotArmDispenser(Node):

    def __init__(self, manual_dispenser_name="panda_robot_arm_dispenser"):
        super().__init__('panda_robot_arm_dispenser')

        # Init PandaArm Client to be able to send commands to the arm
        self._action_client = ActionClient(self, PandaMove, 'panda_arm_as')

        self.group1 = MutuallyExclusiveCallbackGroup()
        self.group3 = MutuallyExclusiveCallbackGroup()

        self._manual_dispenser_name = manual_dispenser_name

        self._state_pub = self.create_publisher(
            DispenserState, "/dispenser_states", 10)
        self._result_pub = self.create_publisher(
            DispenserResult, "/dispenser_results", 10)

        self.current_state = DispenserState()
        self.latest_request = DispenserRequest()

        self.dispensing_now_flag = False

        self._request_sub = self.create_subscription(
            DispenserRequest,
            '/dispenser_requests',
            self.dispenser_request_cb,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self.group1)

        self.object_teleport_client = self.create_client(
            ObjectTeleport, '/object_teleporter')
        while not self.object_teleport_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.req = ObjectTeleport.Request()

        self.timer_period = 0.1
        self.timer = self.create_timer(
            self.timer_period, self.timer_callback, callback_group=self.group3)

    def dispenser_state_publish(self, dispense):

        self.current_state.time = self.get_clock().now().to_msg()

        if dispense:
            self.current_state.mode = DispenserState.BUSY
            self.current_state.request_guid_queue = {
                self.latest_request.request_guid}
        else:
            self.current_state.mode = DispenserState.IDLE
            self.current_state.request_guid_queue.clear()

        self._state_pub.publish(self.current_state)

    def send_dispenser_response(self, status):

        response = DispenserResult()
        response.time = self.get_clock().now().to_msg()
        response.status = status
        response.request_guid = self.latest_request.request_guid
        response.source_guid = self._manual_dispenser_name

        self._result_pub.publish(response)

    def set_robot_arm_task(self, task_name):

        self.get_logger().info("---> Setting Robot ARm task ==> " +
                               str(task_name))
        # Set positions to move to
        pose_array = []
        if task_name == "make_coffee":
            pose_1 = Pose()

            pose_1.position.x = 0.5
            pose_1.position.y = 0.0
            pose_1.position.z = 0.25

            pose_1.orientation.x = 1.0
            pose_1.orientation.y = 0.0
            pose_1.orientation.z = 0.0
            pose_1.orientation.w = 0.0

            pose_2 = Pose()

            pose_2.position.x = 0.0
            pose_2.position.y = 0.5
            pose_2.position.z = 0.25

            pose_2.orientation.x = 1.0
            pose_2.orientation.y = 0.0
            pose_2.orientation.z = 0.0
            pose_2.orientation.w = 0.0
            pose_array.append(pose_1)
            pose_array.append(pose_2)

            self.get_logger().info("Created trajectories for make_coffee TASK")
        else:
            self.get_logger().error("TASK NOT SUPPORTED")

        if len(pose_array) > 0:
            self.get_logger().error("Sending pose array generated=..."+str(pose_array))
            self.send_goal(pose_array)
        else:
            pass

    def dispenser_request_cb(self, msg):

        # We wont process new request until we finish the one we are executing first
        if not self.dispensing_now_flag:
            if msg.target_guid == self._manual_dispenser_name:
                # To avoid that the callback publishes states
                self.get_logger().info("---> Accepted Request for => " +
                                       str(self._manual_dispenser_name))
                self.dispensing_now_flag = True

                self.latest_request = msg

                self.dispenser_state_publish(dispense=self.dispensing_now_flag)
                self.send_dispenser_response(DispenserResult.ACKNOWLEDGED)

                self.set_robot_arm_task(task_name="make_coffee")

            else:
                self.get_logger().warning("This Dispenser request isn't for me =" +
                                          str(msg.target_guid)+" not ="+str(self._manual_dispenser_name))
        else:
            self.get_logger().warning(
                "Request not processed because there is one still being executed")

    def timer_callback(self):

        if not self.dispensing_now_flag:
            self.dispenser_state_publish(dispense=False)
            self.get_logger().info("---> Robot Arm Waiting...")
        else:
            self.get_logger().info("---> Dispensing...")

    def send_goal(self, pose_list):
        self.get_logger().error("Start Sending Goal...")
        goal_msg = PandaMove.Goal()

        goal_msg.goal_pose_array = pose_list

        self.get_logger().info('PandaArmClient send_goal_waiting for server...')
        self._action_client.wait_for_server()
        self.get_logger().info('PandaArmClient send_goal_waiting for server...Done, Sending goal')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self.get_logger().info('PandaArmClient goal sent..')
        self._send_goal_future.add_done_callback(self.goal_response_callback)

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
        self.get_logger().info('Result: {0}'.format(result.result_status))
        self.dispensing_now_flag = False
        # We call the teleport service to teleport the mug
        self.send_request()
        # We tell RMF that we finished
        self.send_dispenser_response(DispenserResult.SUCCESS)

    def send_request(self):

        self.req.new_pose.position.x = -1.0
        self.req.new_pose.position.y = 1.0
        self.req.new_pose.position.z = 0.2
        self.req.object_name = "cute_mug_1"

        self.get_logger().info("Teleport Object ="+str(self.req))
        self.future = self.object_teleport_client.call_async(self.req)
        self.get_logger().info("NO WAIT Teleport Object DONE")

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(
            'Received feedback: {0}'.format(feedback.feedback_current_pose))


def main(args=None):

    rclpy.init(args=args)

    simple_publisher = PandaRobotArmDispenser()

    # We have potentially 3 callback at the same time, 2 for sure
    num_threads = 2

    simple_publisher.get_logger().info('NUM threads='+str(num_threads))

    executor = MultiThreadedExecutor(num_threads=num_threads)
    executor.add_node(simple_publisher)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        simple_publisher.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
