import json
import os

import numpy as np

import websockets
import asyncio
from websockets.server import serve

import rclpy

from std_msgs.msg import String, Bool, Header
from bitbots_msgs.msg import FootPressure, JointCommand

import os

from ament_index_python import get_package_share_directory

from rclpy.node import Node

'''
TODO: Divide into 2 classes. Tkinter and Frontend
'''

AdaptorNode = None

async def server():
    async with serve(get_from_websocket, '0.0.0.0', 8755, ping_interval=None):
        await asyncio.Future()  # run forever

async def get_from_websocket(websocket):
    global AdaptorNode
    async for message in websocket:
        try:
            await websocket.send(message)
            AdaptorNode.frontend_sim_params = json.loads(message)
            AdaptorNode.new_message = True
            await asyncio.sleep(0.1)
        except Exception as e:
            print(str(e))


class WebsocketReceiver(Node):
    def __init__(self):
        super().__init__('websocket_receiver_node')
        
        # create publisher to "/roki/frontend_sim_params" Topic. Data: Bool
        frontend_sim_params_topic = '/roki/frontend_sim_params'
        self.front_params_publisher = self.create_publisher(Bool,
                                                            frontend_sim_params_topic,
                                                            5)
        timer_period = 1  # seconds
        self.timer = self.create_timer(timer_period, self.frontend_sim_params_callback)
        self.i = 0

        # msg creating
        self.msg = Bool()

        self.frontend_sim_params = None
        self.reset = False
        self.new_message = False

    def data_check(self):
        for param_name, param_value in self.frontend_sim_params["data"].items():
            '''
            {"data": {
                "reset": bool
                }
            }
            '''
            if isinstance(param_value, bool):
                self.reset = param_value

    def publish_frontend_sim_params(self):
        # chack data
        self.data_check()
        # print(self.frontend_sim_params["data"])

        # msg filling
        self.msg.data = self.reset

        # msg publishing
        self.front_params_publisher.publish(self.msg)
        # print("HAVE PUBLISHED")
        
    def frontend_sim_params_callback(self):
        if self.frontend_sim_params is not None and self.new_message:
            self.publish_frontend_sim_params()
            print("HAVE PUBLISHED")
            self.reset = False
            self.new_message = False


async def spin_once(minimal_publisher):
    rclpy.spin_once(minimal_publisher)

async def spinning(node):
    while rclpy.ok():
        await spin_once(node)
        await asyncio.sleep(0.01)

async def run(args=None):
    rclpy.init(args=args)

    global AdaptorNode

    # path_to_files = os.path.join(get_package_share_directory("controller"), "config")

    AdaptorNode = WebsocketReceiver()

    websocket_task = asyncio.create_task(server())
    ros2_task = asyncio.create_task(spinning(AdaptorNode))
    await asyncio.gather(websocket_task, ros2_task)

    AdaptorNode.destroy_node()
    rclpy.shutdown()

def main(args=None):
    asyncio.run(run())

if __name__ == '__main__':
    main()
