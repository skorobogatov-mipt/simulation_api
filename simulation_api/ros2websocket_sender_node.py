import rclpy
from rclpy.node import Node
import websockets
import asyncio
import json
import logging
import requests
import os

from websockets.server import serve
from websockets import ConnectionClosedOK
from websockets.frames import Close

from bitbots_msgs.msg import FootPressure, JointCommand, SimulationState

websocket_sender = None
global sim_socket_status
global websocket_to_send
logging.basicConfig(filename='ros2ws_sender.log',
                    filemode='a+',
                    format='%(asctime)s, %(msecs)d - (%(name)s) [%(levelname)s] - %(message)s',
                    datefmt='%H:%M:%S',
                    level=logging.INFO)
logger = logging.getLogger(__name__)

async def server():
    base_url = os.getenv('BASE_RUNNING_URL')
    requests.post(
            url=base_url + '/api/v2/sessions/pod/status_update',
            data={
                'pod_name' : os.getenv('POD_NAME'),
                'ready_ports' : [8755, 8775],
                'required_ports' : [8755, 8775]
            }
    )
    async with serve(send_to_websocket, '0.0.0.0', 8775, ping_interval=None):
        await asyncio.Future()  # run forever

async def send_coro():
    global sim_socket_status
    global websocket_to_send
    while True:
        if sim_socket_status:
            websocket = websocket_to_send
            try:
                await websocket.send(websocket_sender.response_packet)
            except Exception as e:
                logger.warning(e)
                sim_socket_status = False
        await asyncio.sleep(0.01)

async def send_to_websocket(websocket):
    global websocket_sender
    global sim_socket_status
    global websocket_to_send
    logger.info(websocket)
    async for message in websocket:
        packet = json.loads(message)
        if packet is not None and packet["Status"] == websocket_sender.start_word:
            logger.info("Changed to true")
            sim_socket_status = True
            websocket_to_send = websocket
        logger.info("passed loop")
        logger.info(packet)
        if packet is not None and packet["Status"] == "Stop":
            logger.info("Closing" + str(packet))
            sim_socket_status = False
            logger.warning("STOP")
            raise ConnectionClosedOK(Close(1000, "Receive stopping"), Close(1000, "Stopped"))

class WebsocketSender(Node):
    def __init__(self):
        super().__init__('websocket_sender_node')
        self.subscription = self.create_subscription(
            SimulationState,
            '/roki/to_websocket',
            self.sub_callback,
            10,
            )
        self.response_packet = None
        self.start_word = "Running"

    async def sub_callback(self, msg: SimulationState):
        self.response_packet = json.dumps({
            "xpos": list(msg.xpos),
            "xquat": list(msg.xquat),
            "light_xpos": list(msg.light_xpos),
            "light_xdir": list(msg.light_xdir),
            "time": msg.time,
        })
        # print("CALLBACK IS DONE")

async def spin_once(minimal_publisher):
    rclpy.spin_once(minimal_publisher)

async def spinning(node):
    while rclpy.ok():
        await spin_once(node)
        await asyncio.sleep(0.01)

async def run(args=None):
    rclpy.init(args=args)
    global websocket_sender
    global sim_socket_status
    sim_socket_status = False
    websocket_sender = WebsocketSender()
    print(websocket_sender)
    websocket_task = asyncio.create_task(server())
    send_task = asyncio.create_task(send_coro())
    ros2_task = asyncio.create_task(spinning(websocket_sender))
    await asyncio.gather(websocket_task, ros2_task)

    websocket_sender.destroy_node()
    rclpy.shutdown()

def main(args=None):
    asyncio.run(run())

if __name__ == '__main__':
    main()
