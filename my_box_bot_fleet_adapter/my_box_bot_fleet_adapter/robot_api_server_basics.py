#! /usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
import uvicorn
from fastapi import FastAPI
import threading
from rclpy.qos import ReliabilityPolicy, QoSProfile
from rmf_fleet_msgs.msg import RobotState
from object_teleport_msgs.srv import ObjectTeleport
from std_msgs.msg import String
from tf_transformations import quaternion_from_euler
from geometry_msgs.msg import Quaternion
from pydantic import BaseModel
from typing import Optional

app = FastAPI(title="ROS2 Robot Rest API",
              description="This is the API for a ROS2 Fleet of robots using RMF",
              version="1.0.0",)

# CLASSES FOR THE API RETURN AND REQUEST


class Response(BaseModel):
    data: Optional[dict] = None
    success: bool
    msg: str


class Request(BaseModel):
    map_name: str
    task: Optional[str] = None
    destination: Optional[dict] = None
    data: Optional[dict] = None
    speed_limit: Optional[float] = None

#######


###
# MAIN CLASS


class SimpleRobotApiServer(Node):

    def __init__(self, fleet_name="box_bot"):
        print("Init Start")
        self._fleet_name = fleet_name

        super().__init__(self._fleet_name+'_robot_api_server_node')

        ##############
        # INIT SECTION
        ##############
        # Init here your vars, subscribers, publishers, services, actions...

        ################################
        # APP REST API METHOD DEFINITION
        ################################
        # Check Connection
        @app.get('/'+self._fleet_name+'/check_connection/',
                 response_model=Response)
        async def check_connection():
            """
            Return True if connection to the robot API server is successful:
            """
            success, info = self.connection_state_publish()
            data = {'success': success, 'msg': info}

            return data

        #################################
        self.get_logger().info('Init DONE')

    ###############################################################
    # DEFINE HERE YOUR OWN METHODS for interfacing with the robots
    ###############################################################
    def connection_state_publish(self):
        connection_state = True
        message = "Connection to fleet "+self._fleet_name+" OK"
        return connection_state, message


def main(argv=None):
    # Init rclpy and adapter
    rclpy.init(args=argv)

    simple_robot_api_server = SimpleRobotApiServer()

    spin_thread = threading.Thread(
        target=rclpy.spin, args=(simple_robot_api_server,))
    spin_thread.start()

    uvicorn.run(app,
                host='127.0.0.1',
                port='8000',
                log_level='warning')


if __name__ == '__main__':
    main(sys.argv)
