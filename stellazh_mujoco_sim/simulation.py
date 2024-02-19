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

        self.load_models()

    def load_models(self):
        pass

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

if __name__ == "__main__":
    s = Simulation(gui=True, xml_path="/home/user/stellazh_workspace/src/stellazh-description/mjcf/scene.xml")
    if s.gui:
        not_stopped = s.viewer.is_running
    else:
        not_stopped = lambda: True
    while not_stopped():
        s.step()
    s.viewer.close()