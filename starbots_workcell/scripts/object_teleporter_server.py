#! /usr/bin/env python3

import rclpy
from rclpy.node import Node
from object_teleport_msgs.srv import ObjectTeleport
from std_srvs.srv import Empty
from gazebo_msgs.srv import SetEntityState, GetModelList
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Pose


class ObjectTeleporterServer(Node):

    def __init__(self):
        super().__init__('object_teleporter_server_node')
        self.reset_vars()

        self.group1 = MutuallyExclusiveCallbackGroup()
        self.group3 = MutuallyExclusiveCallbackGroup()

        self.srv = self.create_service(
            ObjectTeleport, '/object_teleporter', self.object_teleporter_callback, callback_group=self.group1)

        # Setting up client for the teleport in Gazebo
        self.set_state_srv_name = '/gazebo/set_entity_state'
        self.client_entity_state = self.create_client(
            SetEntityState, self.set_state_srv_name)
        while not self.client_entity_state.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("service "+self.set_state_srv_name +
                                   "not available, waiting again...")

        self.req_entity_state = SetEntityState.Request()

        # Setting up client for the teleport in Gazebo
        self.get_model_list_srv_name = '/get_model_list'
        self.client_get_model_list = self.create_client(
            GetModelList, self.get_model_list_srv_name)
        while not self.client_get_model_list.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("service "+self.get_model_list_srv_name +
                                   "not available, waiting again...")

        self.req_get_model_list = GetModelList.Request()

        # We start a timer to manage the asyncronous calls
        self.timer_period = 0.1
        self.timer = self.create_timer(
            self.timer_period, self.timer_callback, callback_group=self.group3)

        self.get_logger().info('Object Teleporter Server Ready')

    def timer_callback(self):

        if not self.processing_teleport:
            self.get_logger().info("---> Waiting for teleport commands...")
        else:
            self.get_logger().info("---> Teleporting...")

            if self.processing_teleport_fase == "model_list":
                if self.future_get_model_list.done():
                    try:
                        response_model_list = self.future_get_model_list.result()

                        # We check it went ok:
                        if response_model_list.success:

                            check_ok = self.check_model_name_in_gazebo(response_model_list.model_names,
                                                                       self.object_to_teleport)
                            if check_ok:
                                self.make_request_set_state(
                                    self.object_to_teleport,
                                    self.object_to_teleport_pose)
                            else:
                                self.get_logger().error("ERROR, object to teleport NOT in Gazebo=" +
                                                        str(response_model_list.model_names)+"==>["+str(self.object_to_teleport)+"]")
                                self.reset_vars()
                        else:
                            self.get_logger().error("ERROR in Model List call")
                            self.reset_vars()

                    except Exception as e:
                        self.get_logger().error(
                            'Service call failed %r' % (e,))
                else:
                    # Display the message on the console
                    self.get_logger().info("Waiting for response of model list in Gazebo")

            elif self.processing_teleport_fase == "set_state":
                if self.future_set_state.done():
                    try:
                        response_set_state = self.future_set_state.result()
                        # We check it went ok:
                        if response_set_state.success:
                            self.get_logger().info("SUCCESS Set State call")
                        else:
                            self.get_logger().error("ERROR in Set State call")
                        # We have finished teleport
                        self.reset_vars()

                    except Exception as e:
                        self.get_logger().error(
                            'Service call failed %r' % (e,))
                else:
                    # Display the message on the console
                    self.get_logger().info("Waiting for Object to teleport")
            else:
                self.get_logger().error('FASE ERROR'+str(self.processing_teleport_fase))

    def check_model_name_in_gazebo(self, name_list, name):
        return name in name_list

    def reset_vars(self):
        self.processing_teleport = False
        self.processing_teleport_fase = "nothing"
        self.object_to_teleport = "no_object"
        self.object_to_teleport_pose = Pose()

    def object_teleporter_callback(self, request, response):
        self.get_logger().info("Object Teleporter Working...")
        self.object_to_teleport = request.object_name
        self.object_to_teleport_pose = request.new_pose
        self.processing_teleport = True
        self.make_request_get_model_list()

        self.get_logger().info("Object Teleporter Working...DONE")

        response.success = True

        return response

    def make_request_get_model_list(self):
        self.get_logger().info("Requesting Model List in Gazebo...")
        self.future_get_model_list = self.client_get_model_list.call_async(
            self.req_get_model_list)
        self.processing_teleport_fase = "model_list"
        self.get_logger().info("Requesting Model List in Gazebo...DONE")

    def make_request_set_state(self, name, new_pose):
        self.get_logger().info("Requesting Set Model state in Gazebo...")
        self.req_entity_state.state.name = name
        self.req_entity_state.state.pose = new_pose
        self.future_set_state = self.client_entity_state.call_async(
            self.req_entity_state)
        self.processing_teleport_fase = "set_state"
        self.get_logger().info("Requesting Set Model state in Gazebo...DONE")


def main(args=None):
    rclpy.init(args=args)

    ot_server = ObjectTeleporterServer()

    num_threads = 3

    ot_server.get_logger().info('NUM threads='+str(num_threads))

    executor = MultiThreadedExecutor(num_threads=num_threads)
    executor.add_node(ot_server)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        ot_server.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
