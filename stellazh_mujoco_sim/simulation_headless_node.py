#!/usr/bin/env python3
import threading

import rclpy
from stellazh_mujoco_sim.ros_interface import ROSInterface
from stellazh_mujoco_sim.simulation import Simulation
from rclpy.node import Node

def main():
    rclpy.init(args=None)
    simulation = Simulation(False)
    node = Node('mujoco_sim')
    interface = ROSInterface(node, simulation)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    interface.run_simulation()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
