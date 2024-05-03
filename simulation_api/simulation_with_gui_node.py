#!/usr/bin/env python3
import threading

import rclpy
from rclpy.node import Node
from simulation_api.ros_interface import ROSInterface
from simulation_api.simulate import Simulation

def main():
    rclpy.init(args=None)
    simulation = Simulation("/root/workspace/src/simulation_api/simulation_api/setup.json")
    node = Node('mujoco_sim')
    interface = ROSInterface(node, simulation)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    interface.run_simulation()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()