import rclpy
from rclpy.node import Node
import websockets
import asyncio
import json

from websockets.server import serve

from bitbots_msgs.msg import FootPressure, JointCommand, SimulationState

websocket_sender = None
start = False

async def server():
    async with serve(send_to_websocket, '0.0.0.0', 8775):
        await asyncio.Future()  # run forever

async def send_to_websocket(websocket):
    global start
    global websocket_sender
    if start == False:
        try:
            message = await asyncio.wait_for(websocket.recv(), timeout=1)
            packet = json.loads(message)
            if packet["Status"] == websocket_sender.start_word:
                start = True
        except asyncio.TimeoutError:
            print('Simulation Docker do not receive message from Jango to start sending simulation state')
    else:
        await websocket.send(websocket_sender.response_packet)
        # print("HAVE SENT")
        await asyncio.sleep(0.01)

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
    websocket_sender = WebsocketSender()
    print(websocket_sender)
    websocket_task = asyncio.create_task(server())
    ros2_task = asyncio.create_task(spinning(websocket_sender))
    await asyncio.gather(websocket_task, ros2_task)

    websocket_sender.destroy_node()
    rclpy.shutdown()

def main(args=None):
    asyncio.run(run())

if __name__ == '__main__':
    main()