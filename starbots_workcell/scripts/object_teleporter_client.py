#! /usr/bin/env python3

import rclpy
from rclpy.node import Node
from object_teleport_msgs.srv import ObjectTeleport
from random import random


class ClientAsync(Node):

    def __init__(self):
        super().__init__('object_teleporter_client_node')
        self.client = self.create_client(ObjectTeleport, '/object_teleporter')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.req = ObjectTeleport.Request()

        self.get_logger().info('Object Teleporter Client Ready')

    def send_request(self):

        self.req.new_pose.position.x = random()
        self.req.new_pose.position.y = 1.0
        self.req.new_pose.position.z = 0.2
        self.req.object_name = "cute_mug_1"

        self.future = self.client.call_async(self.req)


def main(args=None):
    rclpy.init(args=args)
    client = ClientAsync()
    client.send_request()

    while rclpy.ok():
        rclpy.spin_once(client)
        if client.future.done():
            try:
                response = client.future.result()
            except Exception as e:
                client.get_logger().info(
                    'Service call failed %r' % (e,))
            else:
                client.get_logger().info("RESPONSE from Object Teleporter=="+str(response.success))
            break

    client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
