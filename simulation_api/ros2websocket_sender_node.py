import rclpy
from rclpy.node import Node
import websockets
import asyncio
import json
import logging

from websockets.server import serve
from websockets import ConnectionClosedOK
from websockets.frames import Close
import msgpack

from bitbots_msgs.msg import FootPressure, JointCommand, SimulationState
from std_msgs.msg import Bool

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
    async with serve(send_to_websocket, '0.0.0.0', 8775, ping_interval=None):
        await asyncio.Future()  # run forever

async def send_coro():
    global sim_socket_status
    global websocket_to_send
    while True:
        if sim_socket_status:
            websocket = websocket_to_send
            try:
                packed = msgpack.packb(websocket_sender.response_packet)
                await websocket.send_bytes(packed)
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
        packet = msgpack.unpackb(message, strict_map_key=False)
        if packet is not None and sim_socket_status:
            websocket_sender.frontend_sim_params = packet
            websocket_sender.new_message = True
        packet_status = packet.get("Status", None)
        if packet_status is not None and packet_status == websocket_sender.start_word:
            logger.info("Changed to true")
            sim_socket_status = True
            websocket_to_send = websocket
        logger.info("passed loop")
        logger.info(packet)
        if packet_status is not None and packet_status == "Stop":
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

    def frontend_sim_params_callback(self):
        if self.frontend_sim_params is not None and self.new_message:
            self.publish_frontend_sim_params()
            print("HAVE PUBLISHED")
            self.reset = False
            self.new_message = False

    async def sub_callback(self, msg: SimulationState):
        self.response_packet = json.dumps({
            "xpos": list(msg.xpos),
            "xquat": list(msg.xquat),
            "light_xpos": list(msg.light_xpos),
            "light_xdir": list(msg.light_xdir),
            "time": msg.time,
        })
        # print("CALLBACK IS DONE")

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