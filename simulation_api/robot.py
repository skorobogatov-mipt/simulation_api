from camera import Camera
from actuator import Actuator
from joint import PassiveJoint
from pressure_sensor import PressureSensor
from joint_sensor import JointSensor
from imu import Imu
import mujoco
import numpy as np
import math
import copy
from transforms3d.euler import mat2euler, euler2mat

class Robot:
    def __init__(
            self,
            model,
            data,
            renderer,
            base_link_name,
            floating_base_joint_name,
            joint_ids,
            actuator_ids,
            camera_ids,
            sensor_ids,
            site_ids,
            initial_actuator_positions
    ):
        self.model = model
        self.data = data
        self.renderer = renderer
        self.base_link_name = base_link_name
        self.floating_base_joint_name = floating_base_joint_name
        # passive_joint_ids will be updated later
        print('cur joint ids:', joint_ids)
        self.passive_joint_ids = joint_ids[1:]  # TODO: floating base joint is the smallest id. it should not be in joint ids

        # parsing and initialize actuators
        self.actuator_ids = actuator_ids        # without floating_base_joint
        self.actuator_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, \
                                actuator_id): actuator_id for actuator_id in self.actuator_ids}
        self.actuators = {}
        for actuator_id, actuator_name in zip(self.actuator_ids, self.get_actuator_names()):
            '''
            name="RHipYaw" joint="RHipYaw_joint"
            '''
            print('actuator name:', actuator_name)
            joint_name = actuator_name + "_joint"
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            print('joint name:', joint_name, 'joint_id:', joint_id)
            self.passive_joint_ids.remove(joint_id) # if joint_id belongs to actuator, it should be removed from passive_joint_ids
            self.actuators[actuator_name] = Actuator(self.model, self.data, actuator_id, joint_id)  # VSM
                                                            # joint info should be inside actuator info
        
        # parsing and initialize joints
        self.passive_joint_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, \
                                      passive_joint_id): passive_joint_id for passive_joint_id \
                                                                    in self.passive_joint_ids}
        
        self.passive_joints = {}
        for passive_joint_id, joint_name in zip(self.passive_joint_ids, self.get_passive_joint_names()):
            self.passive_joints[joint_name] = PassiveJoint(self.model, self.data, passive_joint_id)

        # parsing and initialize cameras
        self.camera_ids = camera_ids
        self.camera_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_CAMERA, \
                                    camera_id): camera_id for camera_id in self.camera_ids}
        self.cameras = {}
        for camera_id, camera_name in zip(self.camera_ids, self.get_camera_names()):
            print(f"CAMERA_ID, CAMERA_NAME: {camera_id} and {camera_name}")
            self.cameras[camera_name] = Camera(self.model, self.data, self.renderer, camera_id)
        
        # parsing sensors
        self.sensor_ids = sensor_ids
        self.sensor_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, \
                                    sensor_id): sensor_id for sensor_id in self.sensor_ids}
        
        # parsing sites
        self.site_ids = site_ids
        self.site_name2id = {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SITE, \
                                        site_id): site_id for site_id in self.site_ids}
        
        # parsing imus, jointpos_sensors, jointvel_sensors and pressure_sensors
        self.imu_name2ids = {}
        self.accel_ids = []
        self.accel_site_ids = []
        self.gyro_ids = []
        self.gyro_site_ids = []
        self.quat_ids = []
        self.quat_site_ids = []
        self.pressure_sensor_ids = []
        self.pressure_sensor_name2id = {}
        self.jointpos_sensor_ids = []
        self.jointpos_sensor_name2id = {}
        self.jointvel_sensor_ids = []
        self.jointvel_sensor_name2id = {}
        self.joint_sensor_name2id = {}
        self.filling_sensors()
        self.parsing_IMUs()
        self.joint_sensor_name2id.update(self.jointpos_sensor_name2id)
        self.joint_sensor_name2id.update(self.jointvel_sensor_name2id)

        # initialize pressure_sensors
        self.pressure_sensors = {}
        cutoff, order = 20, 1
        for pressure_sensor_id, pressure_sensor_name in zip(self.pressure_sensor_ids, \
                                                            self.get_pressure_sensor_names()):
            self.pressure_sensors[pressure_sensor_name] = PressureSensor(self.model, self.data, \
                                                                         pressure_sensor_id, cutoff, order)
        
        # initialize imus
        self.imus = {}
        for _, imu_name in enumerate(self.get_imu_names()):
            self.imus[imu_name] = Imu(self.model, self.data, self.imu_name2ids[imu_name])

        self.joint_sensors = {}
        for _, joint_sensor_name in enumerate(self.get_joint_sensor_names()):
            self.joint_sensors[joint_sensor_name] = JointSensor(self.model, self.data, self.joint_sensor_name2id[joint_sensor_name])
        
        self.initial_actuator_positions = initial_actuator_positions

    def filling_sensors(self):
        for sensor_name, sensor_id in self.sensor_name2id.items():
            if self.model.sensor_type[sensor_id] == 1:      # mjSENS_ACCELEROMETER
                self.accel_ids.append(sensor_id)
                self.accel_site_ids.append(self.model.sensor_objid[sensor_id])
            elif self.model.sensor_type[sensor_id] == 3:    # mjSENS_GYRO
                self.gyro_ids.append(sensor_id)
                self.gyro_site_ids.append(self.model.sensor_objid[sensor_id])
            elif self.model.sensor_type[sensor_id] == 26:   # mjSENS_FRAMEQUAT
                self.quat_ids.append(sensor_id)
                self.quat_site_ids.append(self.model.sensor_objid[sensor_id])
            elif self.model.sensor_type[sensor_id] == 4:    # mjSENS_FORCE
                self.pressure_sensor_ids.append(sensor_id)
                new_pressure_sensor = {sensor_name: sensor_id}
                self.pressure_sensor_name2id.update(new_pressure_sensor)
            elif self.model.sensor_type[sensor_id] == 9:    # mjSENS_JOINTPOS
                self.jointpos_sensor_ids.append(sensor_id)
                new_jointpos_sensor = {sensor_name: sensor_id}
                self.jointpos_sensor_name2id.update(new_jointpos_sensor)
            elif self.model.sensor_type[sensor_id] == 10:   # mjSENS_JOINTVEL
                self.jointvel_sensor_ids.append(sensor_id)
                new_jointvel_sensor = {sensor_name: sensor_id}
                self.jointvel_sensor_name2id.update(new_jointvel_sensor)
    
    def parsing_IMUs(self):
        sorted_accel_site_ids = copy.copy(self.accel_site_ids)
        sorted_accel_site_ids.sort()
        sorted_gyro_site_ids = copy.copy(self.gyro_site_ids)
        sorted_gyro_site_ids.sort()
        sorted_quat_site_ids = copy.copy(self.quat_site_ids)
        sorted_quat_site_ids.sort()
        # finding acellerometrs, velocimetrs and frameposes on the same site
        for i, site_id in enumerate(self.site_ids):
            if site_id in sorted_accel_site_ids and \
               site_id in sorted_gyro_site_ids and \
               site_id in sorted_quat_site_ids:
                accel_index = self.accel_site_ids.index(site_id)
                accel_id = self.accel_ids[accel_index]
                accel_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, accel_id)
                gyro_index = self.gyro_site_ids.index(site_id)
                gyro_id = self.gyro_ids[gyro_index]
                gyro_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, gyro_id)
                quat_index = self.quat_site_ids.index(site_id)
                quat_id = self.quat_ids[quat_index]
                quat_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, quat_id)
                new_imu = { "accel" : {accel_name : accel_id},
                                    "gyro" : {gyro_name : gyro_id},
                                    "quat" : {quat_name : quat_id} }
                imu_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SITE, site_id)
                self.imu_name2ids.update({imu_name : new_imu})
        sorted_accel_site_ids.clear()
        sorted_gyro_site_ids.clear()
        sorted_quat_site_ids.clear()

    def set_dynamics(self, contact_damping=-1.0, contact_stiffness=-1.0, lateral_friction=1,
                          spinning_friction=1, rolling_friction=1, restitution=0):
        pass
    def set_alpha(self, alpha, robot_index=1):
        pass
    
    # Steps for simulation step
    def step_cameras(self):
        for camera_name in self.camera_name2id:
            self.cameras[camera_name].camera_step()

    # Steps for simulation step
    def step_cameras_masks(self, geom_id):
        for camera_name in self.camera_name2id:
            self.cameras[camera_name].camera_mask_step(geom_id)
    
    def step_pressure_filters(self):
        pass

    # Interaction with the robot    WITHOUT SENSORS
    def set_robot_pose(self, position, orientation):
        self.data.joint(self.floating_base_joint_name).qpos = position + orientation
    def reset_robot_pose(self, position, orientation, reset_actuators=False):
        self.set_robot_pose(position, orientation)
        self.data.body(self.base_link_name).cvel = [0, 0, 0, 0, 0, 0]
        if reset_actuators:
            self.reset_actuators_to_init_pos()
    def reset_robot_pose_rpy(self, position, rpy, reset_actuators=False):
        quat = self.rpy2quat(rpy)
        self.reset_robot_pose(position, quat, reset_actuators=reset_actuators)
    def reset_base_position_and_orientation(self, pos, quat):
        '''
        VSM Analog to reset_robot pose...
        '''
        pass
    def reset_base_velocity(self, lin_vel, ang_vel):
        self.data.body(self.base_link_name).cvel = ang_vel + lin_vel 
        pass
    def get_frame_world_position(self, link_id):
        return self.data.xpos[link_id], self.data.xquat[link_id]
    def get_robot_pose(self):
        position = self.data.body(self.base_link_name).xpos
        orientation = self.data.body(self.base_link_name).xquat
        position = (position[0], position[1], position[2])
        orientation = (orientation[0], orientation[1], orientation[2], orientation[3])
        return position, orientation
    def get_base_position_and_orientation(self):
        '''
        VSM Analog to get_robot_pose...
        '''
    def get_robot_pose_rpy(self):
        position, orientation = self.get_robot_pose()
        rpy = self.quat2rpy(orientation)
        return position, rpy
    def get_link_pose(self, link_name):
        position = self.data.body(link_name).xpos
        orientation = self.data.body(link_name).xquat
        return position, orientation
    def get_robot_velocity(self):
        '''
        Fucking angle systems
        '''
        result = np.zeros(6, dtype=np.float64)
        base_link_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, self.base_link_name)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                                            base_link_id, result, 0)
        angular_velocity = (result[0], result[1], result[2])
        linear_velocity = (result[3], result[4], result[5])
        return linear_velocity, angular_velocity
        # VSM
        # return result or lin_vel, angl_vel
    
    # Getting names
    def get_passive_joint_names(self):  # in ros_interface;
        return list(self.passive_joint_name2id.keys())
    def get_actuator_names(self):  # added
        return list(self.actuator_name2id.keys())
    def get_sensor_names(self):  # added
        return list(self.sensor_name2id.keys())
    def get_camera_names(self):  # added
        return list(self.camera_name2id.keys())
    def get_pressure_sensor_names(self):
        return list(self.pressure_sensor_name2id.keys())
    def get_imu_names(self):  # added
        return list(self.imu_name2ids.keys())
    def get_joint_sensor_names(self):
        return list(self.joint_sensor_name2id.keys())
    
    # Interaction with robot's actuators and joints
    def randomize_joints(self, torque_bounds, vel_bounds):
        '''
        For actuators and passive_joints
        '''
        pass
    def set_actuator_value(self, name, value, scaled=False, relative=False): # For actuators
        if scaled:
            self.actuators[name].set_scaled_value(value, relative)
        else:
            self.actuators[name].set_value(value, relative)
        
    def reset_joint_to_position(self, name, position): 
        # reset_joint_to_position() For all joints
        '''
        For actuators and passive joints
        '''
        if name in self.get_passive_joint_names():
            self.passive_joints[name].reset_position(position)
        else:
            self.actuators[name].reset_position(position)

    def reset_actuators_to_init_pos(self): # For all joints
        for name in self.get_actuator_names():
            self.reset_joint_to_position(name, math.radians(self.initial_actuator_positions[name]))
            
    def get_joint_values(self, name):
        '''
        By sensors
        For actuators and passive joints
        [position, velocity, forces, torques]
        '''
        if name in self.get_passive_joint_names():
            return self.passive_joints[name].get_state()    
        return self.actuators[name].get_state()
    
    def get_joint_sensor_value(self, name):
        self.joint_sensors[name].get_sensor_value()

    def get_target_actuator_value(self, name): # get actuator control
        '''
        By ctrl
        For actuators
        '''
        return self.actuators[name].get_target_value()
    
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
        position = self.data.body(link_name).xpos
        quat = self.data.body(link_name).xquat
        velocity = self.data.body(link_name).cvel     # mjtNum* cvel; // com-based velocity (rot:lin)
        lin_velocity = velocity[3:]
        ang_velocity = velocity[:3]
        return position, quat, lin_velocity, ang_velocity
    
    # Interaction with robot's IMUs
    def get_imu_quaternion(self, imu_name):
        return self.imus[imu_name].get_imu()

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
            # self.cameras[camera_name].camera_step()
            image = self.cameras[camera_name].get_image()
            image_dict = {camera_name: image}
            images_dict.update(image_dict)
        return images_dict

    def get_image_masks_from_cameras(self, geom_id): # in ros_interface
        masks_dict = {}
        for camera_name in self.camera_name2id:
            # self.cameras[camera_name].camera_mask_step(geom_id)
            # BAD. get_image_mask() receive you mask of geom_id. Architecturely incorrect
            mask = self.cameras[camera_name].get_image_mask()
            masks_dict = {camera_name: mask}
            masks_dict.update(masks_dict)
        return masks_dict

    # Applying forces to robot
    def apply_force(self, body_id, force, position):
        torque = [0, 0, 0]
        mujoco.mj_applyFT(self.model, self.data, force, torque, position,
                                        body_id, self.data.qfrc_actuator)
    def apply_external_force_to_base(self, force):
        torque = np.array([0,0,0], dtype=np.float64)
        position = self.data.body(self.base_link_name).xpos
        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, self.base_link_name)
        mujoco.mj_applyFT(self.model, self.data, force, torque, position,
                                        body_id, self.data.qfrc_applied)
    def apply_external_torque_to_base(self, torque):
        force = np.array([0,0,0], dtype=np.float64)
        position = self.data.body(self.base_link_name).xpos
        body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, self.base_link_name)
        mujoco.mj_applyFT(self.model, self.data, force, torque, position,
                                        body_id, self.data.qfrc_applied)

    def rpy2quat(self, rpy):
        roll, pitch, yaw = rpy
        mat = euler2mat(roll, pitch, yaw, axes='syxz')
        quat = np.zeros(4)
        mat = mat.reshape(9)
        mujoco.mju_mat2Quat(quat, mat)
        return quat
    def quat2rpy(self, quat): # VSM
        # rpy = [0, 0, 0]
        mat = np.zeros(9)
        mujoco.mju_quat2Mat(mat, quat)
        mat = mat.reshape(3, 3)
        pitch, roll, yaw = mat2euler(mat, axes='syxz')
        return (roll, pitch, yaw)

    # VSM
    # def convert_radiant_to_scaled(self, joint_name, radiant ):
    #     pass
    # def convert_scaled_to_radiant(self, joint_name, scaled ):
    #     pass
