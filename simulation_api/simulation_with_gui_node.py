#!/usr/bin/env python3
import threading

import rclpy
from rclpy.node import Node
from simulation_api.ros_interface import ROSInterface
from simulation_api.simulate import Simulation
from ament_index_python import get_package_share_directory

def main():
    rclpy.init(args=None)
    setup_path = get_package_share_directory("simulation_api") + "/config/setup.json"
    simulation = Simulation(setup_path)
    node = Node('mujoco_sim')
    interface = ROSInterface(node, simulation)
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    interface.run_simulation()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()