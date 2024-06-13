'''
# Copyright 2023 Luk Tze Ching.
# All Rights Reserved.

import rclpy
from rclpy.node import Node
import websockets
from websockets.server import serve
import asyncio
import json
import time

from bitbots_msgs.msg import FootPressure, JointCommand, SimulationState

class WebsocketSender(Node):
    def __init__(self):
        super().__init__('websocket_sender_node')
        self.subscription = self.create_subscription(
            SimulationState,
            '/roki/to_websocket',
            self.sub_callback,
            10,
            )
        # self.declare_parameter('server_ip', 'localhost')
        # self.declare_parameter('server_port', 8000)
        # self.declare_parameter('robot_id', rclpy.Parameter.Type.STRING)

        self.server_ip = '172.18.0.2'
        # server_ip = self.get_parameter('server_ip').get_parameter_value().string_value
        self.server_port = '8775'
        # server_port = self.get_parameter('server_port').get_parameter_value().integer_value
        # robot_id = self.get_parameter('robot_id').get_parameter_value().string_value
        # self.get_logger().info(f'websocket ip: {server_ip}')
        # self.get_logger().info(f'websocket port: {server_port}')
        # self.get_logger().info(f'websocket client id: {robot_id}')
        # self.uri = f'ws://{server_ip}:{server_port}/ws/{robot_id}'
        # self.get_logger().info(f'websocket uri: {self.uri}')

        self.msg = None

    """
    This method might implement into another node,
    thus the message send to /to_websocket already
    serialized.
    """
    # async def serialize_data(self, data):
    #     try:
    #         return json.dumps(data)
    #     except Exception as e:
    #         self.get_logger().error(e)
    #         return None


    async def server(self):
        async with serve(self.send_to_websocket, self.server_ip, 8775):
            print("GOVNO a ne server")
            await asyncio.Future()  # run forever


    async def sub_callback(self, msg: SimulationState):
        self.msg = msg
        print(msg)
        # async with websockets.connect(f"ws://{self.server_ip}:{self.server_port}") as websocket:
        # await asyncio.create_task(self.send_to_websocket(websocket))

    async def send_to_websocket(self, websocket):
        while True:
            print(self.msg.xpos, self.msg.xquat, self.msg.light_xpos, self.msg.light_xdir, self.msg.time)
            try:
                response_packet = json.dumps({
                    # "xpos": data.xpos.reshape(-1).tolist(),
                    "xpos": list(self.msg.xpos),
                    # "xquat": data.xquat.reshape(-1).tolist(),
                    "xquat": list(self.msg.xquat),
                    # "light_xpos": data.light_xpos.reshape(-1).tolist(),
                    "light_xpos": list(self.msg.light_xpos),
                    # "light_xdir": data.light_xdir.reshape(-1).tolist(),
                    "light_xdir": list(self.msg.light_xdir),
                    # "time": data.time,
                    "time": self.msg.time,
                })
                # Get message to send from somewhere
                message = response_packet
                # message = input("Enter message to send (WebSocket 1): ")
                await websocket.send(message)

            except Exception as e:
                self.get_logger().error(str(e))


async def spinning(node):
    # while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.01)
    # await asyncio.sleep(0.1)
    print("GOVNO. a ne spinning")
    await asyncio.Future()

async def run(args):
    rclpy.init(args=args)
    websocket_sender = WebsocketSender()

    spin_task = asyncio.gather(spinning(websocket_sender), websocket_sender.server(), )

    try:
        await spin_task
    except asyncio.exceptions.CancelledError:
        pass

    websocket_sender.destroy_node()
    rclpy.shutdown()


def main(args=None):
    asyncio.run(run(args))

if __name__ == '__main__':
    main()
'''

# Copyright 2023 Luk Tze Ching.
# All Rights Reserved.

import rclpy
from rclpy.node import Node
import websockets
import asyncio
import json

from bitbots_msgs.msg import FootPressure, JointCommand, SimulationState

class WebsocketSender(Node):
    def __init__(self):
        super().__init__('websocket_sender_node')
        self.subscription = self.create_subscription(
            SimulationState,
            '/roki/to_websocket',
            self.sub_callback,
            10,
            )

        server_ip = '172.18.0.1'
        server_port = 8775
        self.get_logger().info(f'websocket ip: {server_ip}')
        self.get_logger().info(f'websocket port: {server_port}')
        self.uri = f'ws://{server_ip}:{server_port}'
        self.get_logger().info(f'websocket uri: {self.uri}')

    """
    This method might implement into another node,
    thus the message send to /to_websocket already
    serialized.
    """
    # async def serialize_data(self, data):
    #     try:
    #         return json.dumps(data)
    #     except Exception as e:
    #         self.get_logger().error(e)
    #         return None

    async def sub_callback(self, msg: SimulationState):
        response_packet = json.dumps({
            "xpos": list(msg.xpos),
            "xquat": list(msg.xquat),
            "light_xpos": list(msg.light_xpos),
            "light_xdir": list(msg.light_xdir),
            "time": msg.time,
        })

        if response_packet is not None:
            asyncio.create_task(self.send_to_websocket(response_packet))

    async def send_to_websocket(self, payload):
        try:
            async with websockets.connect(self.uri) as websocket:
                await websocket.send(payload)
                self.get_logger().info('Successfully sent message to server')
                await asyncio.sleep(0)
        except Exception as e:
            self.get_logger().error(str(e))


async def spinning(node):
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        await asyncio.sleep(0.001)


async def run(args, loop: asyncio):
    rclpy.init(args=args)
    websocket_sender = WebsocketSender()

    spin_task = loop.create_task(spinning(websocket_sender))

    try:
        await spin_task
    except asyncio.exceptions.CancelledError:
        pass

    websocket_sender.destroy_node()
    rclpy.shutdown()


def main(args=None):
    loop = asyncio.get_event_loop()
    loop.run_until_complete(run(args, loop=loop))


if __name__ == '__main__':
    main()