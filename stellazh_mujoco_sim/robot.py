from camera import Camera
from actuator import Actuator
from joint import PassiveJoint
from pressure_sensor import PressureSensor
from imu import Imu
import mujoco

# VSM FROM JSON?
pressure_sensors_list = []
imus_list = []


class Robot:
    def __init__(self, model, data, passive_joint_ids, actuator_ids, camera_ids, sensor_ids,
                                                                initial_actuator_positions):
        self.model = model
        self.data = data
        self.passive_joint_ids = passive_joint_ids
        self.passive_joint_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, \
                                      passive_joint_id): passive_joint_id for passive_joint_id \
                                                                    in self.passive_joint_ids}
        self.actuator_ids = actuator_ids
        self.actuator_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, \
                                actuator_id): actuator_id for actuator_id in self.actuator_ids}
        self.camera_ids = camera_ids
        self.camera_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_CAMERA, \
                                    camera_id): camera_id for camera_id in self.camera_ids}
        self.sensor_ids = sensor_ids
        self.sensor_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, \
                                    sensor_id): sensor_id for sensor_id in self.sensor_ids}

        self.pressure_sensor_ids = []
        self.pressure_sensor_name2id = {}
        for sensor_name, sensor_id in zip(self.sensor_name2id.keys(), self.sensor_name2id.values()):
            if sensor_name in pressure_sensors_list:
                self.pressure_sensor_ids.append(sensor_id)
                new_pressure_sensor = {sensor_name: sensor_id}
                self.pressure_sensor_name2id.update(new_pressure_sensor)
        
        self.imu_ids = []
        self.imu_name2id = {}
        for sensor_name, sensor_id in zip(self.sensor_name2id.keys(), self.sensor_name2id.values()):
            if sensor_name in imus_list:
                self.imu_ids.append(sensor_id)
                new_imu = {sensor_name: sensor_id}
                self.imu_name2id.update(new_imu)

        self.initial_actuator_positions = initial_actuator_positions

        self.passive_joints = []
        self.actuators = []
        self.cameras = []
        self.pressure_sensors = []
        self.imus = []

        for passive_joint_id, joint_name in zip(self.passive_joint_ids, self.joint_names):
            self.passive_joints[joint_name] = PassiveJoint(model, data, passive_joint_id)
        for actuator_id, actuator_name in zip(self.actuator_ids, self.actuator_names):
            '''
            name="RHipYaw" joint="RHipYaw_joint"
            '''
            joint_name = actuator_name + "_joint"
            passive_joint_id = self.passive_joint_name2id[joint_name]
            self.actuators[actuator_name] = Actuator(model, data, actuator_id, passive_joint_id)  # VSM. joint info should be inside actuator info
        for camera_id, camera_name in zip(self.camera_ids, self.camera_names):
            self.cameras[camera_name] = Camera(model, data, camera_id)
        for pressure_sensor_id, pressure_sensor_name in zip(self.pressure_sensor_ids, \
                                                            self.pressure_sensor_names):
            self.pressure_sensors[pressure_sensor_name] = PressureSensor(model, data, pressure_sensor_id)
        for imu_id, imu_name in zip(self.imu_ids, self.imu_names):
            self.imus[imu_name] = Imu(model, data, imu_id)
    

    def set_dynamics(self, contact_damping=-1.0, contact_stiffness=-1.0, lateral_friction=1,
                          spinning_friction=1, rolling_friction=1, restitution=0):
        pass
    def set_alpha(self, alpha, robot_index=1):
        pass
    
    # Steps for simulation step
    def step_cameras(self):
        pass
    def step_pressure_filters(self):
        pass

    # Interaction with the robot    WITHOUT SENSORS
    def set_robot_pose(self, position, orientation):
        pass
    def reset_robot_pose(self, position, orientation, reset_joints=False):
        pass
    def reset_robot_pose_rpy(self, position, rpy):
        pass
    def reset_base_position_and_orientation(self, pos, quat):
        pass
    def reset_base_velocity(self, lin_vel, ang_vel):
        pass
    def reset(self ): # reset joints
        pass
    def get_frame_world_position(self, frame_id):
        pass
    def get_robot_pose(self):
        pass
    def get_base_position_and_orientation(self):
        return self.get_robot_pose()
    def get_robot_pose_rpy(self):
        pass
    def get_imu_quaternion(self):
        pass
    def get_link_pose(self, link_name):
        pass
    def get_robot_velocity(self):
        pass
    
    # Getting names
    def get_passive_joint_names(self):  # in ros_interface;
        return list(self.passive_joint_name2id.keys())
    def get_actuator_names(self):  # added
        return list(self.actuator_name2id.keys())
    def get_sensor_names(self):  # added
        return list(self.sensor_name2id.keys())
    def get_camera_names(self):  # added
        return list(self.camera_name2id.keys())
    def get_imu_names(self):  # added
        return list(self.imu_name2id.keys())
    
    # Interaction with robot's actuators and joints
    def randomize_joints(self, torque_bounds, vel_bounds):
        '''
        For actuators and passive_joints
        '''
        pass
    def set_actuator_value(self, name, value, scaled=False, relative=False): # For actuators
        pass
        '''
        self.actuators[name].set_value() or
        self.actuators[name].set_scaled_value()
        '''
    def reset_joint_to_position(self, name, position, velocity=0, is_actuator=False): # reset_joint_to_position() For all joints
        pass
        '''
        For actuators and passive joints
        '''
    def reset_actuators_to_init_pos(self): # For all joints
        pass
        '''
        for name in self.actuator_names:
            self.reset_actuator_to_value(name, math.radians(self.initial_actuator_positions[name]),
                                      velocity=0, is_actuator=True)
        '''
    def get_joint_values(self, name):
        '''
        By sensors
        For actuators and passive joints
        [position, velocity, forces, torques]
        '''
        pass
    def get_target_actuator_value(self, name): # get actuator control
        '''
        By ctrl
        For actuators
        '''
        pass

    # Interaction with robot's sensors
    def get_sensor_value(self, name): # get_joint_position() For all sensors in xml
        return self.data.sensor(name).data
    
    # Interaction with robot's links
    def randomize_links(self, mass_bounds, inertia_bounds ):
        pass
    def randomize_foot_friction(self, restitution_bounds, lateral_friction_bounds,
                                spinning_friction_bounds, rolling_friction_bounds):
        pass
    def get_link_values(self, link_name):
        pass
    
    # Interaction with robot's pressure filters
    def set_filter_params(self, cutoff, order ): # in ros interface
        pass
    def reset_pressure_filters(self ):
        pass
    def get_pressure_sensor_force(self, sensor_name, filtered): # get_sensor_force() pressure_sensors
        pass

    # Interaction with robot's cameras
    def get_images_from_cameras(self): # in ros_interface
        images_dict = {}
        for camera_name in self.camera_name2id:
            self.cameras[camera_name].camera_step()
            image = self.cameras[camera_name].get_image()
            image_dict = {camera_name: image}
            images_dict.update(image_dict)

    # Applying forces to robot
    def apply_force(self, body_id, force, position):
        pass
    def apply_external_force_to_base(self, force):
        pass
    def apply_external_torque_to_base(self, torque):
        pass

    # VSM
    # def convert_radiant_to_scaled(self, joint_name, radiant ):
    #     pass
    # def convert_scaled_to_radiant(self, joint_name, scaled ):
    #     pass