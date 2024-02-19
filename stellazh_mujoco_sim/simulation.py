#!/usr/bin/env python3
import math
import random
import sys
import os
from time import sleep, time
import cv2

# mujoco
import mujoco
import mujoco.viewer

from scipy import signal

# ros stuff
import rclpy
import tf_transformations
import tf2_py
import rospkg
from ament_index_python import get_package_share_directory
from transforms3d.euler import quat2euler, euler2quat
from transforms3d.quaternions import quat2mat, rotate_vector, qinverse

# from stellazh_mujoco_sim.terrain import Terrain
import numpy as np

# import os
# os.environ['MUJOCO_GL']='egl'


class Simulation:
    def __init__(self, gui, xml_path=None, foot_link_names=[], terrain_height=0, field=False, joints_ft=False,
                 robot="stellazh", load_robot=True, render_cameras=True):
        self.gui = gui
        self.paused = False
        self.gravity = True
        self.render_cameras = render_cameras
        self.terrain_height = terrain_height
        self.field_on = field
        self.xml_path = xml_path
        self.foot_link_names = foot_link_names
        self.joints_ft = joints_ft
        self.robot_type = robot
        self.load_robot = load_robot
        self.robot_indexes = []
        self.joints = {}
        self.joint_stall_torques = {}
        self.joint_max_vels = {}
        self.actuators = {}
        self.link_masses = {}
        self.link_inertias = {}
        self.pressure_sensors = {}
        self.cameras = {}
        self.links = {}
        self.torso_ids = {}
        self.last_step_time = 0
        self.realtime = True #[Sol]
        self.time_multiplier = 0
        self.gui_step_counter = 0
        self.cam_step_counter = 0

        # config values
        self.start_position = [0, 0, 0.43]
        # self.start_orientation = p.getQuaternionFromEuler((0, 0.25, 0))
        # # Default PARALLEL model for stellazh robot
        # self.start_orientation = p.getQuaternionFromEuler((0, 0.0, 0))
        self.start_position = [0, 0, 0.9]
        # All joints not mentioned in initial_joint_positions will be setted as fully passive later (!)
        self.initial_joint_positions = {
                                        "RHipRoll": -5,
                                        "RThighPitchFront": -30,
                                        #"RThighPitchBack": 0,
                                        "RShankPitchFront": 30,   
                                        #"RShankPitchBack": 0,
                                        "RAnkleRoll": -5,
                                        "RHipYaw": 0,
                                        "LHipRoll": 5,
                                        "LThighPitchFront": -30,
                                        #"LThighPitchBack": 0,
                                        "LShankPitchFront": 30,   
                                        #"LShankPitchBack": 0,
                                        "LAnkleRoll": 5,
                                        "LHipYaw": 0,
                                        "LShoulderPitch": 0,
                                        "LShoulderRoll": 0,
                                        "LElbowPitch": 0,
                                        "RShoulderPitch": 0,
                                        "RShoulderRoll": 0,
                                        "RElbowPitch": 0,
                                        "HeadYaw": 0,
                                        "HeadPitch": 0,                
                                    }
        
        with open(self.xml_path) as f:
            self.model = mujoco.MjModel.from_xml_string(f.read())
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model)

        if self.gui:
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)#, key_callback=self.handle_gui)
        
        if self.gravity:
           self.model.opt.gravity = (0, 0, -9.81)
        
        self.time = 0

        # cameras

        self.frame_left = None
        self.frame_right = None

        # Engine parameters
        # time step should be at 240Hz (due to pyBullet documentation)
        self.timestep = 0.002
        self.gui_fps = 60
        self.cam_fps = 20
        # standard parameters seem to be best. leave them like they are
        # p.setPhysicsEngineParameter(fixedTimeStep=self.timestep, numSubSteps=1)
        # no real time, as we will publish own clock, but we have option to switch to real_time by waiting
        
        self.model.opt.timestep = self.timestep
        self.last_wall_time = time()
        self.state = {i:[0, 0, 0, 0] for i in range(self.model.njnt)} # value: [array([0]), array([0]), array([0, 0, 0, 0, 0, 0]), array([0])]
        self.joints = {1: {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i): i 
                                                    for i in range(self.model.njnt)} }
        # print(self.joints[1]['RShoulderRoll_joint'])
        self.actuators = {1: {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i 
                                                    for i in range(self.model.nu)} }
        self.sites = {1: {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SITE, i): i 
                                                    for i in range(self.model.nsite)}}

        print(self.sites[1].keys())
        for i, name in enumerate(self.sites[1]):
            if name in ["LLB", "LLF", "LRF", "LRB", "RLB", "RLF", "RRF", "RRB"]:
                #p.enableJointForceTorqueSensor(robot_index, i)
                self.pressure_sensors[name] = PressureSensor(self.model, self.data, name.lower(), i, 1, 10, 5)
                # self.pressure_sensors[name].filter_step()
        print(f"num_of_sensors: {len(self.pressure_sensors)}")
        print(f"bodies: {self.model.nbody}, actuators: {self.model.nu}, joints: {self.model.njnt}, geoms: {self.model.ngeom}")
        for i, elem in enumerate(self.model.geom_bodyid):
            print(f"geom_num: {i}, {mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, elem)}")
        # print(self.model.geom_bodyid)
            # print(mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, i))

        # self.data.site("LLB").qvel

        self.load_models()

    def load_models(self):
        pass

    def pressure_sens(self):
        # pass
        for i, name in enumerate(self.pressure_sensors):
            # print(f'-----------------{name}-----------------')
            self.pressure_sensors[name].filter_step()

    def handle_gui(self, keycode):
        # get keyboard events if gui is active
        if self.gui:
            # check if simulation should continue currently
            while True:
                # reset if R-key was pressed
                rKey = 82
                # gravity
                nKey = 78
                # real time
                tKey = ord('t')
                # real time factor
                zKey = ord('z')
                # randomize terrain
                fKey = ord('f')
                # pause
                spaceKey = 32
                # rotate robot for testing
                jKey = 327
                kKey = ord('k')
                lKey = ord('l')
                # move robot for testing
                qKey = 328
                aKey = 324
                sKey = 322
                dKey = 326
                keys = keycode
                # if rKey in keys and keys[rKey] & p.KEY_WAS_TRIGGERED:
                #     self.reset()
                if spaceKey == keys:
                    self.paused = not self.paused
                if nKey == keys:
                    self.gravity = not self.gravity
                    #self.set_gravity(self.gravity)  
                    print(f"gravity {self.gravity}")
                # if tKey in keys and keys[tKey] & p.KEY_WAS_TRIGGERED:
                #     self.realtime = not self.realtime
                #     print("Realtime is " + str(self.realtime))
                # if zKey in keys and keys[zKey] & p.KEY_WAS_TRIGGERED:
                #     self.time_multiplier = (self.time_multiplier + 1) % 10
                #     print(self.time_multiplier +1)
                # if fKey in keys and keys[fKey] & p.KEY_WAS_TRIGGERED:
                #     # generate new terrain
                #     self.terrain.randomize(self.terrain_height)
                # if jKey in keys and keys[jKey] & p.KEY_WAS_TRIGGERED:
                #     pos, rpy = self.get_robot_pose_rpy()
                #     self.reset_robot_pose_rpy(pos, (rpy[0] + math.radians(30), rpy[1], rpy[2]))
                # if kKey in keys and keys[kKey] & p.KEY_WAS_TRIGGERED:
                #     pos, rpy = self.get_robot_pose_rpy()
                #     self.reset_robot_pose_rpy(pos, (rpy[0], rpy[1] + math.radians(30), rpy[2]))
                # if lKey in keys and keys[lKey] & p.KEY_WAS_TRIGGERED:
                #     pos, rpy = self.get_robot_pose_rpy()
                #     self.reset_robot_pose_rpy(pos, (rpy[0], rpy[1], rpy[2] + math.radians(30)))
                # if qKey in keys and keys[qKey] & p.KEY_WAS_TRIGGERED:
                #     pos, quat = self.get_robot_pose()
                #     self.reset_robot_pose((pos[0] + 0.1, pos[1], pos[2]), quat)
                # if aKey in keys and keys[aKey] & p.KEY_WAS_TRIGGERED:
                #     pos, quat = self.get_robot_pose()
                #     self.reset_robot_pose((pos[0], pos[1] + 0.1, pos[2]), quat)
                # if sKey in keys and keys[sKey] & p.KEY_WAS_TRIGGERED:
                #     pos, quat = self.get_robot_pose()
                #     self.reset_robot_pose((pos[0] - 0.1, pos[1], pos[2]), quat)
                # if dKey in keys and keys[dKey] & p.KEY_WAS_TRIGGERED:
                #     pos, quat = self.get_robot_pose()
                #     self.reset_robot_pose((pos[0], pos[1] - 0.1, pos[2]), quat)
                if not self.paused:
                    break

    #         # sleep long enough to run the simulation in real time and not in accelerated speed
    #         if self.realtime:
    #             # wait till one timestep has actually passed in real time
    #             time_to_sleep = max(0, self.timestep - (time() - self.last_wall_time)) * (self.time_multiplier + 1)
    #             sleep(time_to_sleep)

    #     self.last_wall_time = time()
    #     self.time += self.timestep
    #     #self.time = time()

    # def reset(self, robot_index=1):
        
    def step_cameras(self, robot_index=1):
        self.renderer.update_scene(self.data, "camera_left")
        self.frame_left = cv2.cvtColor(self.renderer.render(), cv2.COLOR_BGR2RGB)
        self.renderer.update_scene(self.data, "camera_right")
        self.frame_right = cv2.cvtColor(self.renderer.render(), cv2.COLOR_BGR2RGB)

    def apply_force(self, link_id, force, position, robot_index=1): # DIFFERENCES: adding torque
        torque = [0, 0, 0]
        mujoco.mj_applyFT(self.model, self.data, force, torque,
                            position, link_id, self.data.qfrc_actuator)
        # self.data.xfrc_applied[link_id]
        # self.data.ctrl[link_id] = position

        '''
        void mj_applyFT(const mjModel* m, mjData* d,
                 const mjtNum[3] force, const mjtNum[3] torque,
                 const mjtNum[3] point, int body, mjtNum* qfrc_target);

        This function can be used to apply a Cartesian force and torque to a point
        on a body, and add the result to the vector mjData.qfrc_applied of all
        applied forces. Note that the function requires a pointer to this vector,
        because sometimes we want to add the result to a different vector.
        '''

    def set_dynamics(self, contact_damping=-1.0, contact_stiffness=-1.0, lateral_friction=1,
                          spinning_friction=1, rolling_friction=1, restitution=0, robot_index=1):
        pass
    def randomize_links(self, mass_bounds, inertia_bounds, robot_index=1):
        pass
    def randomize_joints(self, torque_bounds, vel_bounds, robot_index=1):
        pass
    def randomize_foot_friction(self, restitution_bounds, lateral_friction_bounds, spinning_friction_bounds,
                                rolling_friction_bounds, robot_index=1):
        pass
    def randomize_floor(self, restitution_bounds, lateral_friction_bounds, spinning_friction_bounds,
                        rolling_friction_bounds):
        pass
    def randomize_terrain(self, terrain_height):
        pass
    def set_filter_params(self, cutoff, order, robot_index=1):
        pass
    def reset(self, robot_index=1):
        pass
    def handle_gui(self):
        pass
    def step_pressure_filters(self, robot_index=1):
        pass
    def step_cameras(self, robot_index=1):
        pass
    def step(self):
        # self.handle_gui()
        mujoco.mj_step(self.model, self.data)
        if self.gui:
            if self.gui_step_counter > 1.0 / self.timestep / self.gui_fps:
                self.viewer.sync()
                self.gui_step_counter = 0
            self.gui_step_counter += 1
        if self.render_cameras:
            if self.cam_step_counter > 1.0 / self.timestep / self.cam_fps:
                self.step_cameras()
                self.cam_step_counter = 0
            self.cam_step_counter += 1

      
    def set_gravity(self, active):
        if active:
            self.model.opt.gravity = [0, 0, -9.81]
        else:
            self.model.opt.gravity = [0, 0, 0]
        '''
        These are simulation options and do not affect the compilation
        process in any way; they are simply copied into the low level model.
        Even though mjOption can be modified by the user at runtime,
        it is nevertheless a good idea to adjust it properly through the XML.
        '''
    def set_robot_pose(self, position, orientation, robot_index=1):
        # print(self.model.names)
        # self.data.ctrl[self.joints["floating_base_joint"]] = position
        self.data.joint("floating_base_joint").qpos = position + orientation
    def reset_simulation(self):     # VSM
        self.viewer.close()
        self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
        self.load_models()

    def reset_robot_pose(self, position, orientation, reset_joints=False, robot_index=1):
        '''
        Cartesian position of body frame         (nbody x 3)
        '''
        self.data.joint("floating_base_joint").qpos = position + orientation
        
        '''
        mjtNum* qvel; // velocity (nv x 1)
        '''
        self.data.body("base_link").cvel = [0, 0, 0, 0, 0, 0]

        if reset_joints:
            # we need to reset all joints to, otherwise they still have velocity
            for name in self.joints[robot_index]:
                joint = self.joints[robot_index][name]
                try:
                    pos_in_rad = math.radians(self.initial_joint_positions[name])
                except KeyError:
                    pos_in_rad = 0
                '''
                We nevertheless associate these fields to their corresponding joints,
                for example through d.joint('foo').qpos and d.joint('foo').qvel,
                however the size of these arrays would differ between accessors
                depending on the joint’s type.

                self.data.joint('name').qpos = pos_in_rad
                self.data.joint('name').qvel = 0
                '''
                self.reset_position(pos_in_rad, 0, joint)    
                # VSMM BODY_INDEX - ЗАГЛУШКА
                self.set_position(pos_in_rad, joint)

    def reset_robot_pose_rpy(self, position, rpy, robot_index=1):
        pass
    def get_robot_pose(self, robot_index=1):    # Cartesian position
        position = self.data.body("base_link").xpos
        orientation = self.data.body("base_link").xquat
        sensor_quat = s.data.sensor("body_quat").data
        sensor_pos = s.data.sensor("body_pos").data
        print(f"positions: {position}, {sensor_pos}")
        print(f"quaternions: {orientation}, {sensor_quat}")
        position = (position[0], position[0], position[0])
        orientation = (orientation[0], orientation[1], orientation[2], orientation[3])
        return position, orientation
    def get_imu_quaternion(self):
        _, robot_quat_in_world = self.get_robot_pose()  # Default xpos, maust be correct
        # change order to transform3d standard
        robot_quat_in_world = (robot_quat_in_world[3], robot_quat_in_world[0], robot_quat_in_world[1], robot_quat_in_world[2])
        # get global yaw
        yrp_world_frame = quat2euler(robot_quat_in_world, axes='szxy')
        # remove global yaw rotation from roll and pitch
        yaw_quat = euler2quat(yrp_world_frame[0], 0, 0, axes='szxy')
        rp = rotate_vector((yrp_world_frame[1], yrp_world_frame[2], 0), qinverse(yaw_quat))
        # save in correct order
        rpy = [rp[0], rp[1], 0]
        # convert to quaternion
        quat_wxyz = euler2quat(*rpy)
        # change order to ros standard

        return quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]

    def get_frame_world_position(self, frame_id, robot_index=1):
        return self.data.xpos[frame_id], self.data.xquat[frame_id]
    def get_robot_pose_rpy(self, robot_index=1):
        position, robot_quat_in_world = self.get_robot_pose()
        robot_quat_in_world = (robot_quat_in_world[3], robot_quat_in_world[0], robot_quat_in_world[1], robot_quat_in_world[2])
        # get global yaw
        yrp_world_frame = quat2euler(robot_quat_in_world, axes='szxy')
        rpy = (yrp_world_frame[1], yrp_world_frame[2], yrp_world_frame[0])
        return position, rpy

    def get_link_pose(self, link_name, robot_index=1):  # in global coords
        return s.data.body(link_name).xpos
    def get_robot_velocity(self, robot_index=1):
        '''
        3D linear velocity followed by 3D angular velocity
        '''
        # velocities = self.data.joint("floating_base_joint").qvel
        # linear_v = (velocities[0], velocities[1], velocities[2])
        # angular_v = velocities[3:]
        linear_velocity = self.data.sensor("body_vel").data
        angular_v = self.data.sensor("body_gyro").data
        linear_v = (linear_velocity[0], linear_velocity[1], linear_velocity[2])
        return linear_v, angular_v

    def get_joint_names(self, robot_index=1):
        # names = []
        # for name in self.joints[robot_index]:
        #     joint = self.joints[robot_index][name]
        #     names.append(joint.name)
        # return names
        return list(self.joints[robot_index].keys())
    
    def get_joint_position(self, name, robot_index=1):
        return self.data.joint(name).qpos
    def get_joint_values(self, joint_names, scaled=False, robot_index=1):
        joint_positions = []
        joint_velocities = []
        joint_torques = []
        for joint_name in joint_names:
            joint = self.joints[robot_index][joint_name]
            pos, vel, tor = self.update(joint)
            if scaled:
                joint_positions.append(self.get_scaled_position(joint))
                joint_velocities.append(self.get_scaled_velocity(joint))
            else:
                joint_positions.append(pos)
                joint_velocities.append(vel)
            joint_torques.append(tor)
        return joint_positions, joint_velocities, joint_torques
    def get_link_values(self, link_name, robot_index=1):
        pos_in_world = s.data.body(link_name).xpos
        quat_in_world = s.data.body(link_name).xquat
        veloc = s.data.body('parallel_right_thigh_front_link').cvel     # mjtNum* cvel; // com-based velocity (rot:lin)
        lin_vel_in_world = veloc[3:]
        ang_vel_in_world = veloc[:3]
        return pos_in_world, quat_in_world, lin_vel_in_world, ang_vel_in_world
    
    def get_base_position_and_orientation(self, robot_index=1):
        return self.get_robot_pose()

    def get_sensor_force(self, sensor_name, filtered, robot_index=1):
        force = self.pressure_sensors[sensor_name].get_force()
        if filtered:
            if force[1] is None:
                return 0
            else:
                return force[1]
        else:
            if force[0] is None:
                return 0
            else:
                return force[0]
    def get_images_from_cameras(self, robot_index=1):
        pass

    def getting(self, frame_id=1, joint_name='RHipYaw_joint', joint_names=['RHipYaw_joint'], link_name='base_link', joint_id = 1, sensor_name="LLF", type="filtered"):
        print("-----------------------------GETTING-----------------------------")
        print(f"get_robot_pose: {self.get_robot_pose()}")
        print(f"get_imu_quaternion: {self.get_imu_quaternion()}")
        print(f"get_frame_world_position: {self.get_frame_world_position(frame_id)}")
        print(f"get_robot_pose_rpy: {self.get_robot_pose_rpy()}")
        print(f"get_link_pose: {self.get_link_pose(link_name)}")
        print(f"get_robot_velocity: {self.get_robot_velocity()}")
        print(f"get_joint_names: {self.get_joint_names()}")
        print(f"get_joint_position: {self.get_joint_position(joint_name)}")
        print(f"get_joint_values: {self.get_joint_values(joint_names)}")
        print(f"get_link_values: {self.get_link_values(link_name)}")                               # RAW
        print(f"get_base_position_and_orientation: {self.get_base_position_and_orientation()}")
        print(f"get_sensor_force:")
        print(f"get_images_from_cameras:")
        print(f"get_state: {self.get_state(joint_id)}")
        print(f"get_force: {self.pressure_sensors[sensor_name].get_force()}")
        print(f"get_value: {self.pressure_sensors[sensor_name].get_value(type)}")
        print(f"get_sensor_force: {self.get_sensor_force(sensor_name, True)}")
        print("-----------------------------------------------------------------")
        
    def set_joint_position(self, joint_name, position, scaled=False, relative=False, robot_index=1):
        joint = self.joints[robot_index][joint_name]
        joint_id = self.joints[1][joint_name]
        if scaled:
            self.set_scaled_position(position, relative, joint_id)
        else:
            self.set_position(position, joint_id, relative)
    def set_alpha(self, alpha, robot_index=1):
        pass

    def setting(self, cutoff=0, order=0, position=[0, 0, 0.8], orientation=[0, 0, 0, 0], pos = 0,joint_name='RHipYaw_joint'):
        print("-----------------------------SETTING-----------------------------")
        print(f"set_dynamics: {self.set_dynamics()}")
        print(f"set_filter_params(self, cutoff, order: {self.set_filter_params(cutoff, order)}")
        print(f"set_gravity: {self.set_gravity(True)}")
        print(f"set_robot_pose: {self.set_robot_pose(position, orientation)}")
        print(f"set_joint_position: {self.set_joint_position(joint_name, pos)}")
        print(f"set_alpha: {self.set_alpha(1)}")        #RAW
        print("-----------------------------------------------------------------")

    def reset_joint_to_position(self, joint_name, pos_in_rad, velocity=0, robot_index=1):
        joint_id = self.joints[robot_index][joint_name]
        self.reset_position(pos_in_rad, velocity, joint_id)
        self.set_position(pos_in_rad, joint_id)
    def reset_base_position_and_orientation(self, pos, quat, robot_index=1):
        self.data.joint("floating_base_joint").qpos = pos + quat
    def reset_base_velocity(self, lin_vel, ang_vel, robot_index=1):
        self.data.body("base_link").cvel = ang_vel + lin_vel 
    def reset_joints_to_init_pos(self, robot_index=1):
        for name in self.initial_joint_positions.keys():
            self.reset_joint_to_position(name, math.radians(self.initial_joint_positions[name]), velocity=0,
                                         robot_index=robot_index)
    def reset_pressure_filters(self, robot_index=1):
        for sensor in self.pressure_sensors[robot_index].values():
            sensor.reset()
    def apply_external_force_to_base(self, force, robot_index=1):
        
        torque = np.array([1,1,1], dtype=np.float64) 
        a = np.zeros(3, dtype=np.float64)
        b = np.zeros(3, dtype=np.float64)
        position = np.array([0, 0, 0.8], dtype=np.float64)
        mujoco.mju_d2n(b, position)
        mujoco.mju_d2n(a, torque)
        mujoco.mj_applyFT(self.model, self.data, force, torque, position,
                            5, self.data.qfrc_actuator)
        # print(self.data.qfrc_actuator)
    def apply_external_torque_to_base(self, torque, robot_index=1):
        force = [0, 0, 0]
        mujoco.mj_applyFT(self.model, self.data, force, torque,
                            [0, 0, 0], 1, self.data.qfrc_actuator)
    def convert_radiant_to_scaled(self, joint_name, radiant, robot_index=1):
        joint_id = self.joints[robot_index][joint_name]
        return self.convert_radiant_to_scaled_joint(radiant, joint_id)
    def convert_scaled_to_radiant(self, joint_name, scaled, robot_index=1):
        joint_id = self.joints[robot_index][joint_name]
        return self.convert_scaled_to_radiant_joint(scaled, joint_id)
    '''
    JOINTS FUNCTIONS
    '''
    def update(self, joint_index):      # VSM зачем body_index
        """
        Called just once per step to update state from simulation. Improves performance.
        """
        joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_index)
        '''
        mjtNum* qpos;              // position                                         (nq x 1)
        mjtNum* qvel;              // velocity                                         (nv x 1)
        mjtNum* xfrc_applied;      // applied Cartesian force/torque                   (nbody x 6)
        mjtNum* qfrc_applied;      // applied generalized force                        (nv x 1)
        '''
        position = self.data.joint(joint_name).qpos 
        velocity = self.data.joint(joint_name).qvel
        forces = self.data.xfrc_applied[joint_index]
        applied_torque = self.data.joint(joint_name).qfrc_applied   # always zero VSM 
        self.state[joint_index] = [position, velocity, forces, applied_torque]
        return position, velocity, applied_torque

    def reset_position(self, position, velocity, joint_index):
        joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_index)
        actuator_name = joint_name[:-6]
        if actuator_name in self.actuators[1]:
            actuator_id = self.actuators[1][actuator_name]
            self.data.ctrl[actuator_id] = position
        self.data.joint(joint_name).qpos = position
        self.data.joint(joint_name).qvel = velocity
        
    def disable_motor(self, joint_index):
        joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_index)
        actuator_name = joint_name[:-6]
        if actuator_name in self.actuators[1]:
            actuator_id = self.actuators[1][actuator_name]
            self.data.ctrl[actuator_id] = 0
        self.data.joint(joint_name).qpos = 0
        self.data.joint(joint_name).qvel = 0

    def set_position(self, position, joint_index, relative=False):
        # enforce limits
        if relative:
            position = position + self.state[joint_index][0]

        lowerLimit = self.model.jnt_range[joint_index][0]
        upperLimit = self.model.jnt_range[joint_index][1]
        position = min(upperLimit, max(lowerLimit, position))

        joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_index)
        actuator_name = joint_name[:-6]
        if actuator_name in self.actuators[1]:
            actuator_id = self.actuators[1][actuator_name]
            self.data.ctrl[actuator_id] = 0
        
        '''
        mjtNum*   jnt_actfrcrange;      // range of total actuator force            (njnt x 2)
        max_force = self.model.jnt_actfrcrange[joint_index][1]
        max_veloc = ...
        '''


    def set_scaled_position(self, position, relative, joint_index):
        self.set_position(self.convert_scaled_to_radiant_joint(position, joint_index), joint_index, relative=relative)

    def reset_scaled_position(self, position, joint_index):
        # sets position inside limits with a given position values in [-1, 1]
        self.reset_position(self.convert_scaled_to_radiant_joint(position, joint_index), 0, joint_index)

    def get_state(self, joint_index):
        state = self.state[joint_index]
        return state

    def get_position(self, joint_index):
        return self.state[joint_index][0]

    def get_scaled_position(self, joint_index):
        return self.convert_radiant_to_scaled_joint(self.state[joint_index][0], joint_index)

    def get_velocity(self, joint_index):
        return self.state[joint_index][1]

    def get_scaled_velocity(self, joint_index):
        return self.get_velocity(joint_index) * 0.01

    def get_torque(self, joint_index):
        position, velocity, forces, applied_torque = self.state[joint_index]
        return applied_torque

    def convert_radiant_to_scaled_joint(self, pos, joint_index):
        # helper method to convert to scaled position between [-1,1] for this joint using min max scaling
        lowerLimit = self.model.jnt_range[joint_index][0]
        upperLimit = self.model.jnt_range[joint_index][1]
        mid_position = 0.5 * (lowerLimit + upperLimit)
        return 2 * (pos - mid_position) / (upperLimit - lowerLimit)

    def convert_scaled_to_radiant_joint(self, position, joint_index):
        # helper method to convert to scaled position for this joint using min max scaling
        lowerLimit = self.model.jnt_range[joint_index][0]
        upperLimit = self.model.jnt_range[joint_index][1]
        mid_position = 0.5 * (lowerLimit + upperLimit)
        return position * (upperLimit - lowerLimit) / 2 + mid_position
    
# class VirtualCamera:    # PYBULLET VERSION
#     def __init__(self, name, joint_index, body_index, width=128, height=128, fov=60, near=0.02, far=1):
#         self.joint_index = joint_index
#         self.name = name
#         self.body_index = body_index
#         self.width = width
#         self.height = height

#         self.fov = fov
#         self.aspect = self.width / self.height
#         self.near = near
#         self.far = far

#         self.view_matrix = []
#         self.projection_matrix = []
#         self.cam_pos = 0
#         self.cam_quat = 0

#     def pose_update(self, cam_pos, cam_quat):
#         self.cam_pos = cam_pos
#         self.cam_quat = cam_quat

#     def get_image(self):
#         target_vector = [1, 0, 0]
#         up_vector = [0, 0, 1]
#         rot_cam_to_world = np.array(p.getMatrixFromQuaternion(self.cam_quat)).reshape((3, 3))
#         target_vector = rot_cam_to_world.T.dot(np.array(target_vector))
#         up_vector = rot_cam_to_world.T.dot(np.array(up_vector))
#         self.view_matrix = p.computeViewMatrix(self.cam_pos, [self.cam_pos[i] + target_vector[i] for i in range(3)], 
#                                                 [self.cam_pos[i] + up_vector[i] for i in range(3)])
#         self.projection_matrix = p.computeProjectionMatrixFOV(self.fov, self.aspect, self.near, self.far)
#         p.removeAllUserDebugItems()   
#         p.addUserDebugLine(self.cam_pos, [self.cam_pos[i] + target_vector[i] for i in range(3)], lineColorRGB=[0, 1, 0], lineWidth=5)
#         p.addUserDebugLine(self.cam_pos, [self.cam_pos[i] + up_vector[i] for i in range(3)], lineColorRGB=[1, 0, 0], lineWidth=5)

#         images = p.getCameraImage(self.width,
#                           self.height,
#                           self.view_matrix,
#                           self.projection_matrix,
#                           shadow=True,
#                           renderer=p.ER_BULLET_HARDWARE_OPENGL)
#         rgb = np.reshape(images[2], (self.height, self.width, 4)) #* 1. / 255.
#         return rgb[:,:,:3]
    
class PressureSensor:   # PYBULLET VERSION
    def __init__(self, model, data, name, site_index, body_index, cutoff, order):
        self.model = model
        self.data = data
        self.site_index = site_index
        # self.name = name
        if name in ["llb", "llf", "lrf", "lrb"]:
            self.name = "parallel_left_foot_link"
        elif name in ["rlb", "rlf", "rrf", "rrb"]:
            self.name = "parallel_right_foot_link"
        else:
            self.name = name
        self.body_index = body_index
        nyq = 240 * 0.5  # nyquist frequency from simulation frequency
        normalized_cutoff = cutoff / nyq  # cutoff freq in hz
        self.filter_b, self.filter_a = signal.butter(order, normalized_cutoff, btype='low')
        self.filter_state = None
        self.reset()
        self.unfiltered = 0
        self.filtered = [0]

    def reset(self):
        self.filter_state = signal.lfilter_zi(self.filter_b, self.filter_a)

    def filter_step(self, unfiltered=None):
        print(len(self.data.contact))
        if unfiltered is None:
            contact_force_sum = np.zeros(3)
            contact_force_count = 0
            cp = self.data.contact
            print(len(self.data.contact))
            for i, ci in enumerate(cp):
                body1_id = self.model.geom_bodyid[ci.geom1]
                body2_id = self.model.geom_bodyid[ci.geom2]
                body1_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body1_id)
                body2_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body2_id)
                joint1_id = self.model.body_jntadr[body1_id]
                joint1_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint1_id)
                joint2_id = self.model.body_jntadr[body2_id]
                joint2_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint2_id)
                if body1_id == 0:   # contact with world
                    linkName = body2_name  
                    jointName = joint2_name
                    positionOnB = ci.pos
                    contact_normal = ci.frame[:3]
                    friction = ci.friction
                    forces = self.data.cfrc_ext[body2_id]
                    c_array = np.zeros(6, dtype=np.float64)
                    mujoco.mj_contactForce(self.model, self.data, i, c_array)
                    contact_force = c_array[:3]
                    # print(f"linkName: {linkName}, jointName: {jointName}, positionOnB: {positionOnB}, contact_normal: {contact_normal}, friction: {friction}")
                    # print(f"linkName: {linkName}, jointName: {jointName}, contact_force: {contact_force}, forces: {forces}") #, friction: {friction}")
                    if linkName == self.name:
                        contact_force_sum += np.array(contact_force)
                        contact_force_count += 1
            if contact_force_count > 0: contact_force_sum = contact_force_sum / contact_force_count
            self.unfiltered = contact_force_sum[2]
            self.filtered, self.filter_state = signal.lfilter(self.filter_b, self.filter_a, [self.unfiltered],
                                                          zi=self.filter_state)

    def get_force(self):
        return max(self.unfiltered, 0), max(self.filtered[0], 0)

    def get_value(self, type):
        if type == "filtered":
            return max(self.filtered[0], 0)
        elif type == "raw":
            return max(self.unfiltered, 0)
        elif type == "binary":
            if self.unfiltered > 10:
                return 1
            else:
                return 0
        else:
            print(f"type '{type}' not know")

if __name__ == "__main__":
    s = Simulation(gui=True, xml_path="/home/user/stellazh_workspace/src/stellazh-description/mjcf/scene.xml")
    if s.gui:
        not_stopped = s.viewer.is_running
    else:
        not_stopped = lambda: True
    while not_stopped():
        s.step()
    s.viewer.close()