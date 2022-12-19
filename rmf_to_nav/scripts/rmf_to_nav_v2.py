#! /usr/bin/env python3

from tf_transformations import quaternion_from_euler
from tf_transformations import euler_from_quaternion
from rclpy.qos import ReliabilityPolicy, QoSProfile, HistoryPolicy, DurabilityPolicy
from rmf_fleet_msgs.msg import PathRequest
from rmf_fleet_msgs.msg import Location
from sensor_msgs.msg import BatteryState
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Pose, Quaternion
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from rmf_fleet_msgs.msg import RobotState, RobotMode
import rmf_fleet_msgs


"""
NavigateToPose.action

# Error codes
# Note: The expected priority order of the errors should match the message order
uint16 NONE=0

# goal definition
geometry_msgs/PoseStamped pose
string behavior_tree
---
# result definition
std_msgs/Empty result
uint16 error_code
---
# feedback definition
geometry_msgs/PoseStamped current_pose
builtin_interfaces/Duration navigation_time
builtin_interfaces/Duration estimated_time_remaining
int16 number_of_recoveries
float32 distance_remaining
"""


class RmfToNav(Node):

    def __init__(self, name="barista_1", timer_period=0.1, timer_robot_state_pub_period=0.5):
        super().__init__('nav_to_pose_action_client')

        self.moving_to_waypoint = False
        self.pos1 = True
        self.robot_path_request_list = []
        self.current_task_id = ""
        self.current_location = Location()
        self.current_level_name = "L1"
        self.current_obey_approach_speed_limit = False
        self.current_approach_speed_limit = 0.0
        self.current_waypoint_location = None
        self.current_battery_percent = 100.0

        self.translation_x = -0.5
        self.translation_y = 0.0

        self._timer_period = timer_period
        self._state_pub_period = timer_robot_state_pub_period

        # Load parameters
        self.declare_parameter('robot_name', "robot_X")
        self.declare_parameter('fleet_name', "fleet_X")
        self.getting_params()

        action_server_name = "/"+self.robot_name+"/navigate_to_pose"
        self._action_client = ActionClient(
            self, NavigateToPose, action_server_name)

        self.group3 = MutuallyExclusiveCallbackGroup()

        self.timer = self.create_timer(
            self._timer_period,
            self.timer_callback,
            callback_group=self.group3)

        self.init_subscribers()

        self.init_publishers()

        self.get_logger().info('Client ready...')

    def getting_params(self):

        self.robot_name = self.get_parameter(
            'robot_name').get_parameter_value().string_value

        self.get_logger().info("############### robot_name ==="+str(self.robot_name))

        self.fleet_name = self.get_parameter(
            'fleet_name').get_parameter_value().string_value

        self.get_logger().info("############### fleet_name ==="+str(self.fleet_name))

        self.get_logger().info("############### translation_x ==="+str(self.translation_x))
        self.get_logger().info("############### translation_y ==="+str(self.translation_y))

    def init_subscribers(self):

        self.group1 = MutuallyExclusiveCallbackGroup()
        self.group2 = MutuallyExclusiveCallbackGroup()
        self.group_amcl = MutuallyExclusiveCallbackGroup()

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

        amcl_pose_topic = "/" + self.robot_name + "/amcl_pose"

        self.create_subscription(
            PoseWithCovarianceStamped,
            amcl_pose_topic,
            self.amcl_pose_listener_callback,
            QoSProfile(depth=1,
                       reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL
                       ),
            callback_group=self.group_amcl)
        self.get_logger().info("Create sub for amcl ="+str(amcl_pose_topic))

    def amcl_pose_listener_callback(self, msg):
        """
        ### geometry_msgs/msg/PoseWithCovarianceStamped
        # This expresses an estimated pose with a reference coordinate frame and timestamp

        std_msgs/Header header
                builtin_interfaces/Time stamp
                        int32 sec
                        uint32 nanosec
                string frame_id
        PoseWithCovariance pose
                Pose pose
                        Point position
                                float64 x
                                float64 y
                                float64 z
                        Quaternion orientation
                                float64 x 0
                                float64 y 0
                                float64 z 0
                                float64 w 1
                float64[36] covariance
        """

        self.current_location = self.pose_to_location(msg.pose.pose)
        self.get_logger().info("Updated Robot POSE ="+str(self.current_location))

    def pose_to_location(self, in_pose):
        """
        Pose pose
            Point position
                    float64 x
                    float64 y
                    float64 z
            Quaternion orientation
                    float64 x 0
                    float64 y 0
                    float64 z 0
                    float64 w 1
    float64[36] covariance
        """
        """
        location:
        t:
            sec: 40
            nanosec: 576999999
        x: 9.214224815368652
        y: -9.836607933044434
        yaw: 0.0066444906406104565
        obey_approach_speed_limit: false
        approach_speed_limit: 0.0
        level_name: L1
        index: 0
        """
        out_location = Location()

        try:
            # TODO: COMMENTES TO GO STEP BY STEP
            out_location.x = in_pose.position.x - self.translation_x
            out_location.y = in_pose.position.y - self.translation_y
        except Exception as ex:
            self.get_logger().error('EXCEPTION='+str(ex))

        q = (in_pose.orientation.x, in_pose.orientation.y,
             in_pose.orientation.z, in_pose.orientation.w)

        roll, pitch, yaw = euler_from_quaternion(q)
        out_location.yaw = yaw

        out_location.obey_approach_speed_limit = self.current_obey_approach_speed_limit
        out_location.approach_speed_limit = self.current_approach_speed_limit
        out_location.level_name = self.current_level_name

        return out_location

    def init_publishers(self):
        self.robot_state_msg = RobotState()

        self.robot_request_seq = 0

        name_robot_state_topic = "/robot_state"
        self.robot_state_msg_pub = self.create_publisher(
            RobotState, name_robot_state_topic, 1)

        self.group4 = MutuallyExclusiveCallbackGroup()
        self.timer_state_pub = self.create_timer(
            self._state_pub_period,
            self.robot_state_pub_callback,
            callback_group=self.group3)

    def robot_state_pub_callback(self):
        """
        Robot State def: https://github.com/open-rmf/rmf_internal_msgs/blob/main/rmf_fleet_msgs/msg/RobotState.msg

        string name
        string model

        # task_id is copied in from the most recent Request message,
        # such as ModeRequest, DestinationRequest, or PathRequest
        string task_id

        # The sequence number of this message. Every new message should increment the
        # sequence number by 1.
        uint64 seq

        RobotMode mode
        float32 battery_percent
        Location location
        Location[] path

        # RobotMode.msg: https://github.com/open-rmf/rmf_internal_msgs/blob/main/rmf_fleet_msgs/msg/RobotMode.msg
        uint32 mode
        uint32 MODE_IDLE=0
        uint32 MODE_CHARGING=1
        uint32 MODE_MOVING=2
        uint32 MODE_PAUSED=3
        uint32 MODE_WAITING=4
        uint32 MODE_EMERGENCY=5
        uint32 MODE_GOING_HOME=6
        uint32 MODE_DOCKING=7

        # Use this when a command received from the fleet adapter
        # has a problem and needs to be recomputed.
        uint32 MODE_ADAPTER_ERROR=8

        uint32 MODE_CLEANING=9

        uint64 mode_request_id

        # How to use enums?
        rmf_fleet_msgs.msg.RobotMode.MODE_IDLE
        rmf_fleet_msgs.msg.RobotMode.MODE_MOVING
        """
        new_robot_state = RobotState()
        # We get the latest data
        new_robot_state.name = self.robot_name
        new_robot_state.model = self.fleet_name

        new_robot_state.task_id = self.current_task_id

        new_robot_state.seq = self.robot_request_seq
        self.robot_request_seq += 1

        # Robot Mode, if moving or not for the moment
        # TODO: Add charging mode when detecting charge
        new_mode = RobotMode()
        if self.moving_to_waypoint:
            new_mode.mode = rmf_fleet_msgs.msg.RobotMode.MODE_MOVING
        else:
            new_mode.mode = rmf_fleet_msgs.msg.RobotMode.MODE_IDLE

        new_robot_state.mode = new_mode

        # Battery percent
        new_robot_state.battery_percent = self.current_battery_percent

        # Robot Current Pose, where the robot think it is
        new_robot_state.location = self.current_location

        # Current Waypoint that is being followed.
        # Empty if robot is IDDLE
        if self.current_waypoint_location:
            new_robot_state.path.append(self.current_waypoint_location)
        else:
            new_robot_state.path = []

        self.robot_state_msg_pub.publish(new_robot_state)

    def robot_req_listener_callback(self, msg):
        self.get_logger().info("Evaluating if Request if for us " +
                               str(self.fleet_name)+","+self.robot_name)

        if msg.fleet_name == self.fleet_name and msg.robot_name == self.robot_name:
            self.get_logger().info("I received New Robot Path Request: "+str(msg.path))
            self.robot_path_request_list = msg.path
            self.current_task_id = msg.task_id
            self.get_logger().info("NEW WAYPOINTS TO FOLLOW RECIEVED!")
        else:
            self.get_logger().info("Robot Request not for this robot")
            self.get_logger().info("msg.fleet_name="+str(msg.fleet_name) +
                                   "//"+"self.fleet_name="+str(self.fleet_name))
            self.get_logger().info("msg.robot_name="+str(msg.robot_name) +
                                   "//"+"self.robot_name="+str(self.robot_name))

    def bat_state_listener_callback(self, msg):
        """
        We multiply by 100 because teh custom adapter reads in 100%
        not in 1 percent
        """
        self.current_battery_percent = msg.percentage * 100.0
        self.get_logger().debug('I received as Battery State: "%s"' %
                                str(self.current_battery_percent))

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
        self.clean_locations()

    def clean_locations(self):
        self.current_waypoint_location = None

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
                self.current_waypoint_location = self.robot_path_request_list.pop(
                    0)

                # Location ALWAYS is in RMF coordinates
                # BUT TH EPOSE WE HAVE TO SEND HAS TO BE IN MAP NAV COORDINATES
                try:
                    new_pose.position.x = self.current_waypoint_location.x + self.translation_x
                    new_pose.position.y = self.current_waypoint_location.y + self.translation_y
                except Exception as ex:
                    self.get_logger().error('EXCEPTION2='+str(ex))

                new_pose.orientation = self.yaw_to_quat_msg(
                    self.current_waypoint_location.yaw)

                self.current_obey_approach_speed_limit = self.current_waypoint_location.obey_approach_speed_limit
                self.current_approach_speed_limit = self.current_waypoint_location.approach_speed_limit
                self.current_level_name = self.current_waypoint_location.level_name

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

        num_threads = 6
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
