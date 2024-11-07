import time
import rclpy
from rclpy.node import Node
import sys

from std_msgs.msg import Header

from bitbots_msgs.msg import FootPressure, JointCommand, SimulationState
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, Imu, Image
from cv_bridge import CvBridge
from std_msgs.msg import Float32, Bool
from functools import partial


class ROSInterface():
    def __init__(self, node: Node, simulation, namespace='', declare_parameters=True):
        self.node = node
        self.namespace = namespace
        self.simulation = simulation
        self.namespace = namespace
        self.last_time = time.time()
        # self.last_image_publish_time = 0
        self.last_image_publish_time = {}
        for robot_name in self.simulation.robot_names:
            self.last_image_publish_time[robot_name] = 0
        self.last_image_mask_publish_time = {}
        for robot_name in self.simulation.robot_names:
            self.last_image_mask_publish_time[robot_name] = 0

        # self.image_publish_rate = 5.0
        self.image_publish_rate = {}
        for robot_name in self.simulation.robot_names:
            self.image_publish_rate[robot_name] = 5.0
        self.image_mask_publish_rate = {}
        for robot_name in self.simulation.robot_names:
            self.image_mask_publish_rate[robot_name] = 5.0
        self.last_linear_vel = (0, 0, 0)

        # we just use the first robot
        # self.robot_index = "stellazh"
        '''
        for robot_name in self.simulation.robot_names:
        '''

        self.robot_index = "roki"

        # messages
        # self.real_time_msg = Float32()
        # self.joint_state_msg = JointState()
        # self.joint_state_msg.header.frame_id = "base_link"
        # self.joint_state_msg.name = self.simulation.robots[self.robot_index].get_actuator_names() + \
        #                             self.simulation.robots[self.robot_index].get_passive_joint_names()
        # print(f"Joints: {self.joint_state_msg.name}")

        self.real_time_msg = Float32()
        
        self.joint_state_msgs = {}
        for robot_name in self.simulation.robot_names:
            self.joint_state_msgs[robot_name] = JointState()
            self.joint_state_msgs[robot_name].header.frame_id = robot_name + "/base_link"
            self.joint_state_msgs[robot_name].name = self.simulation.robots[robot_name].get_actuator_names() + \
                                    self.simulation.robots[robot_name].get_passive_joint_names()
            print(f"Joints of {robot_name}: {self.joint_state_msgs[robot_name].name}")

        # self.imu_names = self.simulation.robots[self.robot_index].get_imu_names()
        # self.imu_msgs = {}
        # for imu_name in self.imu_names: 
        #     self.imu_msgs[imu_name] = Imu()
        #     self.imu_msgs[imu_name].header.frame_id = "imu_frame"

        self.imu_names = {}
        self.imu_msgs = {}
        for robot_name in self.simulation.robot_names:
            self.imu_msgs[robot_name] = {}
            self.imu_names[robot_name] = self.simulation.robots[robot_name].get_imu_names()
            for imu_name in self.imu_names[robot_name]: 
                self.imu_msgs[robot_name][imu_name] = Imu()
                self.imu_msgs[robot_name][imu_name].header.frame_id = robot_name + "/imu_frame"
        
        # self.camera_names = self.simulation.robots[self.robot_index].get_camera_names()
        # print(f"CAMERA NAMES::::::{self.camera_names}")
        # self.camera_msgs = {}
        # for camera_name in self.camera_names:
        #     self.camera_msgs[camera_name] = Image()

        self.camera_names = {}
        self.camera_msgs = {}
        for robot_name in self.simulation.robot_names:
            self.camera_names[robot_name] = self.simulation.robots[robot_name].get_camera_names()
            print(f"CAMERA NAMES of {robot_name}::::::{self.camera_names[robot_name]}")
            self.camera_msgs[robot_name] = {}
            for camera_name in self.camera_names[robot_name]:
                self.camera_msgs[robot_name][camera_name] = Image()

        self.camera_mask_msgs = {}
        for robot_name in self.simulation.robot_names:
            self.camera_mask_msgs[robot_name] = {}
            for camera_name in self.camera_names[robot_name]:
                self.camera_mask_msgs[robot_name][camera_name] = Image()


        self.clock_msg = Clock()
        self.foot_msg_left = FootPressure()
        self.foot_msg_left.header.frame_id = 'l_sole'
        self.foot_msg_right = FootPressure()
        self.foot_msg_right.header.frame_id = 'r_sole'

        # self.odom_msg = Odometry()
        # self.odom_msg.header.frame_id = "odom"
        # self.odom_msg.child_frame_id = "base_link"

        self.odom_msgs = {}
        for robot_name in self.simulation.robot_names:
            self.odom_msgs[robot_name] = Odometry()
            self.odom_msgs[robot_name].header.frame_id = "odom"
            self.odom_msgs[robot_name].child_frame_id = "base_link"

        # necessary to use this as part of a different node
        if declare_parameters:
            self.node.declare_parameter("contact_stiffness", 0.0)
            self.node.declare_parameter("spinning_friction", 0.0)
            self.node.declare_parameter("contact_damping", 0.0)
            self.node.declare_parameter("lateral_friction", 0.0)
            self.node.declare_parameter("rolling_friction", 0.0)
            self.node.declare_parameter("restitution", 0.0)
            self.node.declare_parameter("cutoff", 0)
            self.node.declare_parameter("order", 0)

        self.node.add_on_set_parameters_callback(self.parameters_callback)

        self.simulation.set_dynamics(
            contact_damping=self.node.get_parameter("contact_damping").get_parameter_value().double_value,
            contact_stiffness=self.node.get_parameter("contact_stiffness").get_parameter_value().double_value,
            lateral_friction=self.node.get_parameter("lateral_friction").get_parameter_value().double_value,
            spinning_friction=self.node.get_parameter("spinning_friction").get_parameter_value().double_value,
            rolling_friction=self.node.get_parameter("rolling_friction").get_parameter_value().double_value,
            restitution=self.node.get_parameter("restitution").get_parameter_value().double_value)
        self.simulation.set_filter_params(self.node.get_parameter("cutoff").get_parameter_value().integer_value,
                                          self.node.get_parameter("order").get_parameter_value().integer_value)

        # create publisher to "/roki/to_websocket" Topic. Data: [...], [...]
        self.sim_state_fps = 30
        simulation_state_topic = "/roki/to_websocket"
        self.simulation_state_publisher = self.node.create_publisher(
            SimulationState,
            simulation_state_topic,
            10,
            )
        simulation_state_timer_period = 1 / self.sim_state_fps  # seconds
        self.simulation_state_timer = self.node.create_timer(
            simulation_state_timer_period, 
            self.simulation_state_publisher_callback,
            )
        self.simulation_state_i = 0
        
        # publisher
        self.left_foot_pressure_publisher = self.node.create_publisher(FootPressure,
                                                                       self.namespace + "foot_pressure_left/raw", 1)
        self.right_foot_pressure_publisher = self.node.create_publisher(FootPressure,
                                                                        self.namespace + "foot_pressure_right/raw", 1)
        self.left_foot_pressure_publisher_filtered = self.node.create_publisher(FootPressure,
                                                                                self.namespace + "foot_pressure_left/filtered",
                                                                                1)
        self.right_foot_pressure_publisher_filtered = self.node.create_publisher(FootPressure,
                                                                                 self.namespace + "foot_pressure_right/filtered",
                                                                                 1)
        # self.joint_publisher = self.node.create_publisher(JointState, self.namespace + "joint_states_parallel", 1)
        self.joint_publishers = {}
        for robot_name in self.simulation.robot_names:
            self.joint_publishers[robot_name] = self.node.create_publisher(JointState, self.namespace + robot_name + "/joint_states_parallel", 1)
        
        #self.imu_publisher = self.node.create_publisher(Imu, self.namespace + "imu/data_raw", 1)

        # self.imu_publisher = self.node.create_publisher(Imu, self.namespace + "imu/data", 1)

        # self.imu_publishers = {}
        # for imu_name in self.imu_names:
        #     self.imu_publishers[imu_name] = self.node.create_publisher(Imu, self.namespace + "imu/data", 1)

        self.imu_publishers = {}
        for robot_name in self.simulation.robot_names:
            self.imu_publishers[robot_name] = {}
            for imu_name in self.imu_names[robot_name]:
                self.imu_publishers[robot_name][imu_name] = self.node.create_publisher(Imu, self.namespace + robot_name + "/" + imu_name + "/data", 1)

        # self.camera_left_publisher = self.node.create_publisher(Image, self.namespace + "camera_left/raw", 1)
        # self.camera_right_publisher = self.node.create_publisher(Image, self.namespace + "camera_right/raw", 1)
        self.camera_publishers = {}
        for robot_name in self.simulation.robot_names:
            self.camera_publishers[robot_name] = {}
            for camera_name in self.camera_names[robot_name]:
                print(f"camera_publishers[{robot_name}][{camera_name}]")
                self.camera_publishers[robot_name][camera_name] = self.node.create_publisher(Image, self.namespace + camera_name + "/raw", 1)
        
        self.camera_mask_publishers = {}
        for robot_name in self.simulation.robot_names:
            self.camera_mask_publishers[robot_name] = {}
            for camera_name in self.camera_names[robot_name]:
                print(f"camera_mask_publishers[{robot_name}][{camera_name}]")
                self.camera_mask_publishers[robot_name][camera_name] = self.node.create_publisher(Image, self.namespace + camera_name + "/true_mask", 1)

        self.is_masks_available = False
        self.mask_id = 3

        self.clock_publisher = self.node.create_publisher(Clock, self.namespace + "clock", 1)
        self.real_time_factor_publisher = self.node.create_publisher(Float32, self.namespace + "real_time_factor", 1)
        
        # self.true_odom_publisher = self.node.create_publisher(Odometry, self.namespace + "true_odom", 1)

        self.true_odom_publishers = {}
        for robot_name in self.simulation.robot_names:
            self.true_odom_publishers[robot_name] = self.node.create_publisher(Odometry, self.namespace + robot_name + "/true_odom", 1)


        self.cop_l_pub_ = self.node.create_publisher(PointStamped, self.namespace + "cop_l", 1)
        self.cop_r_pub_ = self.node.create_publisher(PointStamped, self.namespace + "cop_r", 1)

        # subscriber
        # self.joint_goal_subscriber = self.node.create_subscription(JointCommand,
        #                                                            #self.namespace + "DynamixelController/command",
        #                                                            self.namespace + "DynamixelController_parallel/command",
        #                                                            self.joint_goal_cb, 1)
        self.joint_goal_subscribers = {}
        for robot_name in self.simulation.robot_names:
            self.joint_goal_subscribers[robot_name] = self.node.create_subscription(JointCommand,
                                                            self.namespace + robot_name + "/DynamixelController_parallel/command",
                                                            partial(self.joint_goal_cb, robot_name=robot_name),
                                                            1)

        # create publisher to "/roki/frontend_sim_params" Topic. Data: Bool
        self.reset_subscriber = self.node.create_subscription(Bool,
                                    self.namespace + "/" + robot_name + "/frontend_sim_params",
                                    self.reset_cb,
                                    1,
        )

        self.mask_available_subscriber = self.node.create_subscription(Bool,
                                    self.namespace + "/" + robot_name + "/checker_start",
                                    self.mask_available_cb,
                                    1,
        )

        self.mask_unavailable_subscriber = self.node.create_subscription(Bool,
                                    self.namespace + "/" + robot_name + "/checker_stop",
                                    self.mask_unavailable_cb,
                                    1,
        )
        
        # CVBridge for cameras
        self.cv_bridge = CvBridge()

    def step(self):
        self.simulation.step()
        for robot_name in self.simulation.robot_names:
            self.publish_joints(robot_name)
            self.publish_imu(robot_name)
            self.publish_cameras(robot_name)
            # self.publish_foot_pressure()
            self.publish_true_odom(robot_name)
            if self.is_masks_available:
                self.publish_camera_masks(robot_name, self.mask_id)
        
        self.clock_msg.clock = Time(seconds=int(self.simulation.time),
                                    nanoseconds=self.simulation.time % 1 * 1e9).to_msg()
        self.clock_publisher.publish(self.clock_msg)
        self.compute_real_time_factor()

    def run_simulation(self, duration=None, sleep=0):
        start_time = self.node.get_clock().now().seconds_nanoseconds()[0] + \
                     self.node.get_clock().now().seconds_nanoseconds()[1] / 1e9
        while rclpy.ok() and (duration is None or (self.node.get_clock().now().seconds_nanoseconds()[0] +
                                                   self.node.get_clock().now().seconds_nanoseconds()[1] / 1e9)
                              - start_time < duration):
            self.step()
            time.sleep(sleep)

    def compute_real_time_factor(self):
        time_now = time.time()
        self.real_time_msg.data = self.simulation.timestep / (time_now - self.last_time)
        self.last_time = time_now
        self.real_time_factor_publisher.publish(self.real_time_msg)

    def get_joint_state_msg(self, robot_name):
        positions = []
        velocities = []
        efforts = []
        for name in self.joint_state_msgs[robot_name].name:
            # joint = self.simulation.joints[self.robot_index][name]
            if name in self.simulation.robots[robot_name].get_actuator_names():
                actuator = self.simulation.robots[robot_name].actuators[name]
                actuator.update()
                position, velocity, forces, applied_torque = actuator.get_state()
            else:
                passive_joint = self.simulation.robots[robot_name].passive_joints[name]
                passive_joint.update()
                position, velocity, forces, applied_torque = passive_joint.get_state()
            # this is necessary to update the joint state
            # it is not done automatically in the simulation step, since we might not need this info

            # self.simulation.update(joint)
            # position, velocity, forces, applied_torque = self.simulation.get_state(joint)

            positions.append(float(position))
            velocities.append(float(velocity))
            efforts.append(float(applied_torque))
        self.joint_state_msgs[robot_name].position = positions
        self.joint_state_msgs[robot_name].velocity = velocities
        self.joint_state_msgs[robot_name].effort = efforts
        self.joint_state_msgs[robot_name].header.stamp = Time(seconds=int(self.simulation.time),
                                                 nanoseconds=self.simulation.time % 1 * 1e9).to_msg()
        return self.joint_state_msgs[robot_name]

    def publish_joints(self, robot_name):
        self.joint_publishers[robot_name].publish(self.get_joint_state_msg(robot_name))

    def get_imu_msg(self, robot_name, imu_name):

        #position, orientation = self.simulation.get_robot_pose()
        # position, orientation = self.simulation.get_frame_world_position(self.simulation.imu_id)
        
        # self.imu_msg.orientation.x = orientation[0]
        # self.imu_msg.orientation.y = orientation[1]
        # self.imu_msg.orientation.z = orientation[2]
        # self.imu_msg.orientation.w = orientation[3]
        # linear_vel, angular_vel = self.simulation.get_robot_velocity()
        # self.imu_msg.angular_velocity.x = angular_vel[0]
        # self.imu_msg.angular_velocity.y = angular_vel[1]
        # self.imu_msg.angular_velocity.z = angular_vel[2]
        # # simple acceleration computation by using diff of velocities
        # linear_acc = tuple(map(lambda i, j: i - j, self.last_linear_vel, linear_vel))
        # self.last_linear_vel = linear_vel
        # # adding gravity to the acceleration
        # r, p, y = euler_from_quaternion(orientation)
        # gravity = [r * 9.81, p * 9.81, y * 9.81]
        # linear_acc = tuple([linear_acc[0] + gravity[0], linear_acc[1] + gravity[1], linear_acc[2] + gravity[2]])
        # self.imu_msg.linear_acceleration.x = linear_acc[0]
        # self.imu_msg.linear_acceleration.y = linear_acc[1]
        # self.imu_msg.linear_acceleration.z = linear_acc[2]
        orientation, angular_vel, linear_accel = self.simulation.robots[robot_name].imus[imu_name].get_imu()
        self.imu_msgs[robot_name][imu_name].orientation.x = orientation[0]
        self.imu_msgs[robot_name][imu_name].orientation.y = orientation[1]
        self.imu_msgs[robot_name][imu_name].orientation.z = orientation[2]
        self.imu_msgs[robot_name][imu_name].orientation.w = orientation[3]
        self.imu_msgs[robot_name][imu_name].angular_velocity.x = angular_vel[0]
        self.imu_msgs[robot_name][imu_name].angular_velocity.y = angular_vel[1]
        self.imu_msgs[robot_name][imu_name].angular_velocity.z = angular_vel[2]
        self.imu_msgs[robot_name][imu_name].linear_acceleration.x = linear_accel[0]
        self.imu_msgs[robot_name][imu_name].linear_acceleration.y = linear_accel[1]
        self.imu_msgs[robot_name][imu_name].linear_acceleration.z = linear_accel[2]
        self.imu_msgs[robot_name][imu_name].header.stamp = Time(seconds=int(self.simulation.time),
                                        nanoseconds=int(self.simulation.time % 1 * 1e9)).to_msg()
        return self.imu_msgs[robot_name][imu_name]
    
    def get_image_msgs(self, robot_name):
        # imgs = self.simulation.get_images_from_cameras()
        # if imgs["camera_left"] is not None and imgs["camera_right"] is not None:
        #     img_raw_left, img_raw_right = imgs["camera_left"], imgs["camera_right"]
        #     self.camera_left_msg = self.cv_bridge.cv2_to_imgmsg(img_raw_left, encoding='rgb8')
        #     self.camera_left_msg.header.frame_id = "camera_left"
        #     self.camera_left_msg.header.stamp = Time(seconds=int(self.simulation.time),
        #                                     nanoseconds=int(self.simulation.time % 1 * 1e9)).to_msg()
        #     self.camera_right_msg = self.cv_bridge.cv2_to_imgmsg(img_raw_right, encoding='rgb8')
        #     self.camera_right_msg.header.frame_id = "camera_right"
        #     self.camera_right_msg.header.stamp = Time(seconds=int(self.simulation.time),
        #                                     nanoseconds=int(self.simulation.time % 1 * 1e9)).to_msg()
        #     return [self.camera_left_msg, self.camera_right_msg]
        # else:
        #     return [Image()] 
        imgs = self.simulation.robots[robot_name].get_images_from_cameras()
        for camera_name in self.camera_names[robot_name]:
            if imgs[camera_name] is not None:
                img_raw = imgs[camera_name]
                self.camera_msgs[robot_name][camera_name] = self.cv_bridge.cv2_to_imgmsg(img_raw, encoding='rgb8')
                self.camera_msgs[robot_name][camera_name].header.frame_id = camera_name
                self.camera_msgs[robot_name][camera_name].header.stamp = Time(seconds=int(self.simulation.time),
                                                nanoseconds=int(self.simulation.time % 1 * 1e9)).to_msg()
            else:
                self.camera_msgs[robot_name][camera_name] = Image()
        return self.camera_msgs[robot_name]

    def get_image_masks_msgs(self, robot_name, geom_id):
        masks = self.simulation.robots[robot_name].get_image_masks_from_cameras(geom_id)
        for camera_name in self.camera_names[robot_name]:
            if masks[camera_name] is not None:
                img_raw = masks[camera_name]
                self.camera_mask_msgs[robot_name][camera_name] = self.cv_bridge.cv2_to_imgmsg(img_raw, encoding='passthrough')
                self.camera_mask_msgs[robot_name][camera_name].header.frame_id = camera_name
                self.camera_mask_msgs[robot_name][camera_name].header.stamp = Time(seconds=int(self.simulation.time),
                                                nanoseconds=int(self.simulation.time % 1 * 1e9)).to_msg()
            else:
                self.camera_mask_msgs[robot_name][camera_name] = Image()
        return self.camera_mask_msgs[robot_name]


    def publish_cameras(self, robot_name):
        # if self.simulation.time - self.last_image_publish_time > 1 / self.image_publish_rate:
        #     msgs = self.get_image_msgs()
        #     if len(msgs) > 1:
        #         image_msg_left, image_msg_right = msgs[0], msgs[1]
        #         self.camera_left_publisher.publish(image_msg_left)
        #         self.camera_right_publisher.publish(image_msg_right)
        #     else:
        #         self.camera_left_publisher.publish(msgs[0])
        #     self.last_image_publish_time = self.simulation.time

        if self.simulation.time - self.last_image_publish_time[robot_name] > 1 / self.image_publish_rate[robot_name]:
            msgs = self.get_image_msgs(robot_name)
            for camera_name in self.camera_names[robot_name]:
                self.camera_publishers[robot_name][camera_name].publish(msgs[camera_name])
            self.last_image_publish_time[robot_name] = self.simulation.time

    def publish_camera_masks(self, robot_name, geom_id):
        # if self.simulation.time - self.last_image_publish_time > 1 / self.image_publish_rate:
        #     msgs = self.get_image_msgs()
        #     if len(msgs) > 1:
        #         image_msg_left, image_msg_right = msgs[0], msgs[1]
        #         self.camera_left_publisher.publish(image_msg_left)
        #         self.camera_right_publisher.publish(image_msg_right)
        #     else:
        #         self.camera_left_publisher.publish(msgs[0])
        #     self.last_image_publish_time = self.simulation.time

        if self.simulation.time - self.last_image_mask_publish_time[robot_name] > 1 / self.image_mask_publish_rate[robot_name]:
            self.node.get_logger().info("I am IN")
            msgs = self.get_image_masks_msgs(robot_name, geom_id)
            for camera_name in self.camera_names[robot_name]:
                self.camera_mask_publishers[robot_name][camera_name].publish(msgs[camera_name])
            self.last_image_mask_publish_time[robot_name] = self.simulation.time
    
    def publish_imu(self, robot_name):
        #self.node.get_logger().info(f"Publishing IMU msg with time.seconds={int(self.simulation.time)}, nanoseconds = {int(self.simulation.time % 1 * 1e9)}")
        for imu_name in self.imu_names[robot_name]:
            self.imu_publishers[robot_name][imu_name].publish(self.get_imu_msg(robot_name, imu_name))

    def get_pressure_filtered_left(self):
        if len(self.simulation.pressure_sensors) == 0:
            self.node.get_logger().warn_once("No pressure sensors found in simulation model")
            return self.foot_msg_left
        f_llb = self.simulation.pressure_sensors[self.robot_index]["LLB"].get_force()
        f_llf = self.simulation.pressure_sensors[self.robot_index]["LLF"].get_force()
        f_lrf = self.simulation.pressure_sensors[self.robot_index]["LRF"].get_force()
        f_lrb = self.simulation.pressure_sensors[self.robot_index]["LRB"].get_force()
        self.foot_msg_left.left_back = float(f_llb[1])
        self.foot_msg_left.left_front = float(f_llf[1])
        self.foot_msg_left.right_front = float(f_lrf[1])
        self.foot_msg_left.right_back = float(f_lrb[1])
        return self.foot_msg_left

    def get_pressure_filtered_right(self):
        if len(self.simulation.pressure_sensors) == 0:
            self.node.get_logger().warn_once("No pressure sensors found in simulation model")
            return self.foot_msg_right
        f_rlb = self.simulation.pressure_sensors[self.robot_index]["RLB"].get_force()
        f_rlf = self.simulation.pressure_sensors[self.robot_index]["RLF"].get_force()
        f_rrf = self.simulation.pressure_sensors[self.robot_index]["RRF"].get_force()
        f_rrb = self.simulation.pressure_sensors[self.robot_index]["RRB"].get_force()
        self.foot_msg_right.left_back = float(f_rlb[1])
        self.foot_msg_right.left_front = float(f_rlf[1])
        self.foot_msg_right.right_front = float(f_rrf[1])
        self.foot_msg_right.right_back = float(f_rrb[1])
        return self.foot_msg_right

    def publish_foot_pressure(self):
        # some models dont have sensors
        if len(self.simulation.pressure_sensors) == 0:
            self.node.get_logger().warn_once("No pressure sensors found in simulation model")
            return



        f_llb = self.simulation.pressure_sensors[self.robot_index]["LLB"].get_force()
        f_llf = self.simulation.pressure_sensors[self.robot_index]["LLF"].get_force()
        f_lrf = self.simulation.pressure_sensors[self.robot_index]["LRF"].get_force()
        f_lrb = self.simulation.pressure_sensors[self.robot_index]["LRB"].get_force()

        f_rlb = self.simulation.pressure_sensors[self.robot_index]["RLB"].get_force()
        f_rlf = self.simulation.pressure_sensors[self.robot_index]["RLF"].get_force()
        f_rrf = self.simulation.pressure_sensors[self.robot_index]["RRF"].get_force()
        f_rrb = self.simulation.pressure_sensors[self.robot_index]["RRB"].get_force()

        self.foot_msg_left.left_back = float(f_llb[0])
        self.foot_msg_left.left_front = float(f_llf[0])
        self.foot_msg_left.right_front = float(f_lrf[0])
        self.foot_msg_left.right_back = float(f_lrb[0])
        self.left_foot_pressure_publisher.publish(self.foot_msg_left)

        self.foot_msg_right.left_back = float(f_rlb[0])
        self.foot_msg_right.left_front = float(f_rlf[0])
        self.foot_msg_right.right_front = float(f_rrf[0])
        self.foot_msg_right.right_back = float(f_rrb[0])
        self.right_foot_pressure_publisher.publish(self.foot_msg_right)

        self.foot_msg_left.left_back = float(f_llb[1])
        self.foot_msg_left.left_front = float(f_llf[1])
        self.foot_msg_left.right_front = float(f_lrf[1])
        self.foot_msg_left.right_back = float(f_lrb[1])
        self.left_foot_pressure_publisher_filtered.publish(self.foot_msg_left)

        self.foot_msg_right.left_back = float(f_rlb[1])
        self.foot_msg_right.left_front = float(f_rlf[1])
        self.foot_msg_right.right_front = float(f_rrf[1])
        self.foot_msg_right.right_back = float(f_rrb[1])
        self.right_foot_pressure_publisher_filtered.publish(self.foot_msg_right)

        # center position on foot
        pos_x = 0.085
        pos_y = 0.045
        threshold = 0.0

        cop_l = PointStamped()
        cop_l.header.frame_id = "l_sole"
        cop_l.header.stamp = Time(seconds=int(self.simulation.time),
                                  nanoseconds=self.simulation.time % 1 * 1e9).to_msg()
        sum_of_forces = f_llb[1] + f_llf[1] + f_lrf[1] + f_lrb[1]
        if sum_of_forces > threshold:
            cop_l.point.x = (f_llf[1] + f_lrf[1] - f_llb[1] - f_lrb[1]) * pos_x / sum_of_forces
            cop_l.point.x = max(min(cop_l.point.x, pos_x), -pos_x)
            cop_l.point.y = (f_llf[1] + f_llb[1] - f_lrf[1] - f_lrb[1]) * pos_y / sum_of_forces
            cop_l.point.y = max(min(cop_l.point.y, pos_y), -pos_y)
        else:
            cop_l.point.x = 0.0
            cop_l.point.y = 0.0
        self.cop_l_pub_.publish(cop_l)

        cop_r = PointStamped()
        cop_r.header.frame_id = "r_sole"
        cop_r.header.stamp = Time(seconds=int(self.simulation.time),
                                  nanoseconds=self.simulation.time % 1 * 1e9).to_msg()
        sum_of_forces = f_rlb[1] + f_rlf[1] + f_rrf[1] + f_rrb[1]
        if sum_of_forces > threshold:
            cop_r.point.x = (f_rlf[1] + f_rrf[1] - f_rlb[1] - f_rrb[1]) * pos_x / sum_of_forces
            cop_r.point.x = max(min(cop_r.point.x, pos_x), -pos_x)
            cop_r.point.y = (f_rlf[1] + f_rlb[1] - f_rrf[1] - f_rrb[1]) * pos_y / sum_of_forces
            cop_r.point.y = max(min(cop_r.point.y, pos_y), -pos_y)
        else:
            cop_r.point.x = 0.0
            cop_r.point.y = 0.0
        self.cop_r_pub_.publish(cop_r)

    def publish_true_odom(self, robot_name):
        position, orientation = self.simulation.robots[robot_name].get_robot_pose()
        self.odom_msgs[robot_name].pose.pose.position.x = position[0]
        self.odom_msgs[robot_name].pose.pose.position.y = position[1]
        self.odom_msgs[robot_name].pose.pose.position.z = position[2]
        self.odom_msgs[robot_name].pose.pose.orientation.x = orientation[0]
        self.odom_msgs[robot_name].pose.pose.orientation.y = orientation[1]
        self.odom_msgs[robot_name].pose.pose.orientation.z = orientation[2]
        self.odom_msgs[robot_name].pose.pose.orientation.w = orientation[3]
        self.true_odom_publishers[robot_name].publish(self.odom_msgs[robot_name])

    def joint_goal_cb(self, msg: JointCommand, robot_name):
        # only put new goals into the goal vector
        i = 0
        for name in msg.joint_names:
            # [Sol] The commanded joint positions from walk engine for Stellazh can be a mess of serial and parallel one's
            # So if current simulated model doesn't contain the servo mentioned - just skip it in try/catch
            try:
                self.simulation.robots[robot_name].actuators[name].set_value(msg.positions[i])                
            except KeyError:
                pass
            i += 1
        

    def reset_cb(self, msg):
        # self.node.get_logger().info(f"reset: {msg.data}")
        if msg.data:
            self.simulation.reset_simulation()

    # def get_mask(self, body):
    #     self.simulation.get_mask(robot_name, body)
    #     mask = None
    #     msg = None
    #     self.true_mask_publisher.publish(msg)

    # ID of body is hardcoded in the begining of this script
    def mask_available_cb(self, msg):
        if msg.data:
            self.is_masks_available = True

    def mask_unavailable_cb(self, msg):
        if msg.data:
            self.is_masks_available = False

    def parameters_callback(self, params):
        # we just get all parameters again, since it is easier
        #todo I think this does not really work like this?? needs testing
        self.node.get_logger().warn("Not sure if this parameter callback works.")
        self.simulation.set_dynamics(
            contact_damping=self.node.get_parameter("contact_damping").get_parameter_value().double_value,
            contact_stiffness=self.node.get_parameter("contact_stiffness").get_parameter_value().double_value,
            lateral_friction=self.node.get_parameter("lateral_friction").get_parameter_value().double_value,
            spinning_friction=self.node.get_parameter("spinning_friction").get_parameter_value().double_value,
            rolling_friction=self.node.get_parameter("rolling_friction").get_parameter_value().double_value,
            restitution=self.node.get_parameter("restitution").get_parameter_value().double_value)
        self.simulation.set_filter_params(self.node.get_parameter("cutoff").get_parameter_value().integer_value,
                                          self.node.get_parameter("order").get_parameter_value().integer_value)

    def simulation_state_publisher_callback(self):
        msg = SimulationState(
            header=Header(
                stamp=self.node.get_clock().now().to_msg(),
            ),
        )

        # get values
        xpos, xquat, light_xpos, light_xdir = self.get_simulation_state()
        
        # msg filling
        msg.xpos = xpos
        msg.xquat = xquat
        msg.light_xpos = light_xpos
        msg.light_xdir = light_xdir
        
        # dirty hack. It shoud be replaced when forces will be available
        msg.time = 0.

        # msg publishing
        self.simulation_state_publisher.publish(msg)
        self.simulation_state_i += 1

    def get_simulation_state(self):
        xpos, xquat = self.simulation.get_bodies_info()
        light_xpos, light_xdir = self.simulation.get_light_info()
        return xpos.reshape(-1).tolist(), xquat.reshape(-1).tolist(), light_xpos.reshape(-1).tolist(), light_xdir.reshape(-1).tolist()
