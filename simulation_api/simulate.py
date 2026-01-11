import sys
import os
current_file_dir = os.path.dirname(os.path.abspath(__file__))
print(f"#################################{current_file_dir}")
sys.path.append(current_file_dir)
from robot import Robot
import mujoco
import mujoco.viewer
from dm_control import mjcf
from dm_control import mujoco
import numpy as np
import json

class Simulation:
    def __init__(self, config_file, gui=True, gravity=True):
        self.config_file = config_file
        print(self.config_file, config_file)
        self.scene_objects = None
        self.arena = None
        self.physics = None
        self.model = None
        self.data = None

        self.num_robot = None

        self.gui = gui
        self.gravity = gravity
        self.timestep = 0.002
        self.gui_fps = 60
        self.gui_step_counter = 0
        self.time = 0
        self.render_cameras = True
        self.cam_fps = 3
        self.cam_step_counter = 0
        '''
        Important to pause simulation while load_models() is running
        '''
        self.load_models()

        self.robots = {}
        self.robot_names = []
        self.robot2max_joint_id = {}
        # Example: {stellazh: 26, roki: 52} -> stellazh_joints: 0, ..., 26; roki_joints: 27, ..., 52
        self.robot2max_ctrl_id = {}
        # Example: {stellazh: 17, roki: 42} -> stellazh_actuators: 0, ..., 17; roki_actuators: 18, ..., 42
        self.robot2max_camera_id = {}
        # Example: {stellazh: 1, roki: 2} -> stellazh_cameras: 0, 1; roki_cameras: 2
        self.robot2max_sensor_id = {}
        # Example: {stellazh: 56} -> stellazh_sensors: 0, ..., 56
        self.robot2max_site_id = {}
        # Example: {stellazh: 10} -> stellazh_sites: 0, ..., 10
        
        self.robot2init_actuator_poses = {} # {stellazh: (np.pi / 4, ..., np.pi / 3)} tuple of initial poses of all actuators of each robot
        self.robot2init_actuator_poses['stellazh'] = {"RHipRoll": -5,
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
                                                    "HeadPitch": 0                
                                                    }
        self.robot2init_actuator_poses['roki'] = {}
        self.robot2init_actuator_poses['ball'] = {}
        self.robot2init_actuator_poses['box'] = {}
        self.robot2init_actuator_poses['ur5e'] = {}
        self.robot2init_actuator_poses['piper'] = {}
        self.robot2init_actuator_poses['conveyor'] = {}

        self.get_robot_elements()
        self.add_robots()

        if self.gui:
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
        
        self.geom_id = 3

    def handle_gui(self):
        pass

    def set_dynamics(self, contact_damping=-1.0, contact_stiffness=-1.0, lateral_friction=1,
                        spinning_friction=1, rolling_friction=1, restitution=0 ):
        pass

    def set_filter_params(self, cutoff, order ):
        pass

    def randomize_floor(self, restitution_bounds, lateral_friction_bounds, spinning_friction_bounds,
                        rolling_friction_bounds):
        pass
    def randomize_terrain(self, terrain_height):
        pass
    def set_gravity(self, active):
        pass
    def load_config(self):
        print(f"!!!!!!!!!!!!!!!!!!!!!{self.config_file}")
        with open(self.config_file, 'r') as f:
            self.scene_objects = json.load(f)
        self.num_robot = len(self.scene_objects["Robots"].keys())
    def load_models(self):
        self.load_config()
        self.arena = mjcf.from_path(self.scene_objects["Scene"]["path_to_xml"])
        object_site_index = self.add_robot_models()
        self.add_object_models(object_site_index)
        
        self.physics = mjcf.Physics.from_mjcf_model(self.arena)
        self.model = self.physics.model._model
        self.data = self.physics.data._data
        self.renderer = mujoco.Renderer(self.model)
        mujoco.mj_saveLastXML("output.xml", self.model)
        if self.gravity:
           self.model.opt.gravity = (0, 0, -9.81)
    def add_robot_models(self, physics_active=True):
        site_index = 0
        for i, robot_name in enumerate(self.scene_objects["Robots"].keys()):
            robot_path = self.scene_objects["Robots"][robot_name]["path_to_xml"]
            for robot_index in range(self.scene_objects["Robots"][robot_name]["num_of_robots"]):
                robot = mjcf.from_path(robot_path)
                site_name = "attachment_site_" + str(site_index)
                spawn_position = self.scene_objects["Robots"][robot_name]["spawn_position"]
                spawn_position[1] += robot_index # XXX this is dirty
                spawn_quat = self.scene_objects["Robots"][robot_name]["spawn_quat"]
                spawn_site = self.arena.worldbody.add(
                    'site',
                    name=site_name,
                    pos=spawn_position,
                    quat=spawn_quat,
                    group=4 # make it invisible
                )
                frame = spawn_site.attach(robot)
                frame.add('freejoint', name='floating_base_joint')
                site_index += 1
        return site_index
    def add_object_models(self, start_index):
        site_index = start_index
        for i, object_name in enumerate(self.scene_objects["Objects"].keys()):
            object_path = self.scene_objects["Objects"][object_name]["path_to_xml"]
            for object_index in range(self.scene_objects["Objects"][object_name]["num_of_objects"]):
                object = mjcf.from_path(object_path)
                site_name = "attachment_site_" + str(site_index)
                spawn_position = self.scene_objects["Objects"][object_name]["spawn_position"]
                spawn_position[1] += object_index
                spawn_quat = self.scene_objects["Objects"][object_name]["spawn_quat"]
                spawn_site = self.arena.worldbody.add(
                    'site',
                    name=site_name,
                    pos=spawn_position,
                    quat=spawn_quat,
                    group=4 # make it invisible
                )
                frame = spawn_site.attach(object)
                frame.add('freejoint', name='floating_base_joint')
                site_index += 1
    def get_robot_elements(self):
        self.get_robot_names()
        self.get_robot_joints()
        self.get_robot_actuators()
        self.get_robot_cameras()
        self.get_robot_sensors()
        self.get_robot_sites()

        print('robot names: ', self.robot_names)
        print('robot 2 max joint id: ', self.robot2max_joint_id)
        print('robot 2 max ctrl id: ', self.robot2max_ctrl_id)
        print('robot 2 max camera id: ', self.robot2max_camera_id)
        print('robot 2 max sensor id: ', self.robot2max_sensor_id)
        print('robot 2 max site id: ', self.robot2max_site_id)
    def add_robots(self):
        first_joint_id = 0
        first_actuator_id = 0
        first_camera_id = 0
        first_sensor_id = 0
        first_site_id = self.num_robot
        print('robot names:', self.robot_names)
        for i, robot_name in enumerate(self.robot_names):
            base_link_name = robot_name + '/'
            floating_base_joint_name = base_link_name + 'floating_base_joint/' # standard naming
            joint_ids, first_joint_id = self.get_robot_joint_ids(robot_name, first_joint_id)
            actuator_ids, first_actuator_id = self.get_robot_actuator_ids(robot_name, first_actuator_id)
            camera_ids, first_camera_id = self.get_robot_camera_ids(robot_name, first_camera_id)
            sensor_ids, first_sensor_id = self.get_robot_sensor_ids(robot_name, first_sensor_id)
            site_ids, first_site_id = self.get_robot_site_ids(robot_name, first_site_id)
            print(joint_ids, actuator_ids)
            print('robot_name: ', robot_name)
            print('joint ids: ', joint_ids)
            print('Creating Robot class...')
            self.robots[robot_name] = Robot(
                self.model,
                self.data,
                self.renderer,
                base_link_name,
                floating_base_joint_name,
                joint_ids, actuator_ids,
                camera_ids,
                sensor_ids,
                site_ids,
                self.robot2init_actuator_poses[robot_name.split('_')[0]],
            )

    def get_robot_names(self):
        for body_id in range(1, self.model.nbody):
            body_name = mujoco.mj_id2name(self.model, \
                                          mujoco.mjtObj.mjOBJ_BODY, body_id)
            if body_name[-1] == '/':
                self.robot_names.append(body_name[:-1])

    ############### GETTING ROBOT'S INDEXES ###############

    def get_robot_joint_ids(self, robot_name, first_joint_id):
        joint_ids = []
        if robot_name in self.robot2max_joint_id.keys():
            joint_ids = [id for id in range(first_joint_id, \
                                            self.robot2max_joint_id[robot_name] + 1)]
            first_joint_id = self.robot2max_joint_id[robot_name] + 1    
        return joint_ids, first_joint_id

    def get_robot_actuator_ids(self, robot_name, first_actuator_id):
        actuator_ids = []
        if robot_name in self.robot2max_ctrl_id.keys():
            actuator_ids = [id for id in range(first_actuator_id, \
                                               self.robot2max_ctrl_id[robot_name] + 1)]
            first_actuator_id = self.robot2max_ctrl_id[robot_name] + 1
        return actuator_ids, first_actuator_id

    def get_robot_camera_ids(self, robot_name, first_camera_id):
        camera_ids = []
        if robot_name in self.robot2max_camera_id.keys():
            camera_ids = [id for id in range(first_camera_id, \
                                             self.robot2max_camera_id[robot_name] + 1)]
            first_camera_id = self.robot2max_camera_id[robot_name] + 1
        return camera_ids, first_camera_id

    def get_robot_sensor_ids(self, robot_name, first_sensor_id):
        sensor_ids = []
        if robot_name in self.robot2max_sensor_id.keys():
            sensor_ids = [id for id in range(first_sensor_id, \
                                             self.robot2max_sensor_id[robot_name] + 1)]
            first_sensor_id = self.robot2max_sensor_id[robot_name] + 1
        return sensor_ids, first_sensor_id

    def get_robot_site_ids(self, robot_name, first_site_id):
        site_ids = []
        if robot_name in self.robot2max_site_id.keys():
            site_ids = [id for id in range(first_site_id, \
                                           self.robot2max_site_id[robot_name] + 1)]
            first_site_id = self.num_robot + self.robot2max_site_id[robot_name] + 1
        return site_ids, first_site_id

    ############### IN HELP TO GETTING ROBOT'S INDEXES ###############

    def get_robot_joints(self):
        prev_robot_name = ""
        for joint_id in range(self.model.njnt - 1, -1, -1):
            joint_name = mujoco.mj_id2name(self.model, \
                                           mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            robot_name = joint_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_joint_id = {robot_name: joint_id}
                self.robot2max_joint_id.update(robot2max_joint_id)
            prev_robot_name = robot_name

    def get_robot_actuators(self):
        prev_robot_name = ""
        for actuator_id in range(self.model.nu - 1, -1, -1):
            actuator_name = mujoco.mj_id2name(self.model, \
                                              mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
            robot_name = actuator_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_ctrl_id = {robot_name: actuator_id}
                self.robot2max_ctrl_id.update(robot2max_ctrl_id)
            prev_robot_name = robot_name

    def get_robot_cameras(self):
        prev_robot_name = ""
        for camera_id in range(self.model.ncam - 1, -1, -1):
            camera_name = mujoco.mj_id2name(self.model, \
                                            mujoco.mjtObj.mjOBJ_CAMERA, camera_id)
            robot_name = camera_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_camera_id = {robot_name: camera_id}
                self.robot2max_camera_id.update(robot2max_camera_id)
            prev_robot_name = robot_name

    def get_robot_sensors(self):
        prev_robot_name = ""
        for sensor_id in range(self.model.nsensor - 1, -1, -1):
            sensor_name = mujoco.mj_id2name(self.model, \
                                            mujoco.mjtObj.mjOBJ_SENSOR, sensor_id)
            robot_name = sensor_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_sensor_id = {robot_name: sensor_id}
                self.robot2max_sensor_id.update(robot2max_sensor_id)
            prev_robot_name = robot_name

    def get_robot_sites(self):
        prev_robot_name = ""
        '''
        First sites are attachment_sites.
        Their number is equal to num of robots
        '''
        for site_id in range(self.model.nsite - 1, (-1 + self.num_robot), -1):
            site_name = mujoco.mj_id2name(self.model, \
                                          mujoco.mjtObj.mjOBJ_SITE, site_id)
            robot_name = site_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_site_id = {robot_name: site_id}
                self.robot2max_site_id.update(robot2max_site_id)
            prev_robot_name = robot_name
    
    def get_light_info(self):
        return self.data.light_xpos, self.data.light_xdir

    def get_bodies_info(self):
        return self.data.xpos, self.data.xquat

    def step(self):
        mujoco.mj_step(self.model, self.data)
        if self.gui:
            if self.gui_step_counter > 1.0 / self.timestep / self.gui_fps:
                self.viewer.sync()
                self.gui_step_counter = 0
            self.gui_step_counter += 1
        if self.render_cameras:
            if self.cam_step_counter > 1.0 / self.timestep / self.cam_fps:
                self.robots["piper"].step_cameras()
                self.robots["piper"].step_cameras_masks(self.geom_id)
                self.cam_step_counter = 0
            self.cam_step_counter += 1
        self.time += self.timestep

    def reset_simulation(self):
        '''
        IT IS DIRTY HACK. NO RESET NOW AT ALL!!! TODO: rewrite this hack.
        '''
        for i, robot_name in enumerate(self.scene_objects["Robots"].keys()):
            if self.scene_objects["Robots"][robot_name]["num_of_robots"] > 0:
                spawn_pose = self.scene_objects["Robots"][robot_name]["spawn_position"]
                spawn_quat = self.scene_objects["Robots"][robot_name]["spawn_quat"]
                self.robots[robot_name].reset_robot_pose(spawn_pose, spawn_quat)


if __name__ == '__main__':
    config_file = "setup.json"
    simulation = Simulation(config_file)
    attachment_site = mujoco.mj_id2name(simulation.model, mujoco.mjtObj.mjOBJ_SITE, 2)
    for i in range(simulation.model.njnt):
        print(mujoco.mj_id2name(simulation.model, mujoco.mjtObj.mjOBJ_JOINT, i))
    t = 0.
    pos = np.sin(t)
    print(simulation.robots.keys())
    robot_name = 'roki'
    iter = 0
    while True:
        # simulation.robots["roki"].set_robot_pose([0., 0., 0.3], [0., 0., 1., 1.])
        if iter % 100 == 0:
            print(f"pose: {simulation.robots[robot_name].get_robot_pose()[1]}")
            print(f"pose_rpy: {simulation.robots[robot_name].get_robot_pose_rpy()[1]}")

        
        simulation.robots["roki"].actuators["roki/left_shoulder_pitch"].set_value(np.sin(t))
        t += 0.1 
        iter += 1
        simulation.step()
