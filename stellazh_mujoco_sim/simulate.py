from robot import Robot
import mujoco
import mujoco.viewer
from dm_control import mjcf
from dm_control import mujoco
import PIL.Image
import matplotlib.pyplot as plt
import time
import cv2

class Simulation:
    def __init__(self, xml_path_to_scene, xml_paths_to_robots, gui=True, gravity=True):
        self.xml_path_to_scene = xml_path_to_scene
        self.arena = None
        self.physics = None
        self.model = None
        self.data = None

        self.xml_paths_to_robots = xml_paths_to_robots
        self.num_robot = len(xml_paths_to_robots)

        self.gui = gui
        self.gravity = gravity
        self.timestep = 0.002
        self.gui_fps = 60
        self.gui_step_counter = 0
        self.time = 0
        '''
        Important to pause simulation while load_models() is running
        '''
        
        self.load_models()

        self.robots = {}
        self.robot_names = []
        self.ids = {}
        self.robot2max_joint_id = {}    # {stellazh: 26, roki: 52} -> stellazh_joints: 0, ..., 26; roki_joints: 27, ..., 52
        self.robot2max_ctrl_id = {}     # {stellazh: 17, roki: 42} -> stellazh_actuators: 0, ..., 17; roki_actuators: 18, ..., 42
        self.robot2max_camera_id = {}   # {stellazh: 1, roki: 2} -> stellazh_cameras: 0, 1; roki_cameras: 2
        self.robot2max_sensor_id = {}   # {stellazh: 56} -> stellazh_sensors: 0, ..., 56
        self.robot2max_site_id = {}     # {stellazh: 10} -> stellazh_sites: 0, ..., 10
        '''
        self.ids = {'stellazh': (joint_num, actuator_num, camera_num, sensor_num, site_num)}
        '''
        self.add_robots()

        if self.gui:
            self.viewer = mujoco.viewer.launch_passive(self.model, self.data)

    def handle_gui(self):
        pass

    def randomize_floor(self, restitution_bounds, lateral_friction_bounds, spinning_friction_bounds,
                        rolling_friction_bounds):
        pass
    def randomize_terrain(self, terrain_height):
        pass
    def set_gravity(self, active):
        pass

    def load_models(self):
        self.arena = mjcf.from_path(self.xml_path_to_scene)
        self.add_robot_models()
        
        self.physics = mjcf.Physics.from_mjcf_model(self.arena)
        self.model = self.physics.model._model
        self.data = self.physics.data._data
        # mujoco.mj_saveLastXML("output.xml", self.model._model)
        if self.gravity:
           self.model.opt.gravity = (0, 0, -9.81)
        
    def get_model_params(self):
        return self.arena.njnt, self.arena.nsite, self.arena.nu, self.arena.nsensor, self.arena.nq, self.arena.nv, self.arena.nu, self.arena.na, self.arena.nbody
    def add_robot_models(self, physics_active=True):
        spawn_pos = [(0.0, 0.0, 0.8), (1.0, 0.0, 0.4)]
        for i, robot_path in enumerate(self.xml_paths_to_robots):
            robot = mjcf.from_path(robot_path)
            site_name = "attachment_site_" + str(i)
            spawn_site = self.arena.worldbody.add('site', name=site_name, pos=spawn_pos[i], quat="1. 0. 0. 1.")
            spawn_site.attach(robot).add('freejoint', name='floating_base_joint')
    def add_robots(self):
        self.find_robot_names()
        self.find_robot_joints()
        self.find_robot_actuators()
        self.find_robot_cameras()
        self.find_robot_sensors()
        self.find_robot_sites()
        for i, robot_name in enumerate(self.robot_names):
            # self.robots[robot_name] = Robot(self.model, self.data)
            pass
        print(self.robot_names, self.robot2max_joint_id, self.robot2max_ctrl_id, \
              self.robot2max_camera_id, self.robot2max_sensor_id, self.robot2max_site_id)
    def find_robot_names(self):
        for body_id in range(1, self.model.nbody):
            body_name = mujoco.mj_id2name(self.model, \
                                          mujoco.mjtObj.mjOBJ_BODY, body_id)
            if body_name[-1] == '/':
                self.robot_names.append(body_name[:-1])
    def find_robot_joints(self):
        prev_robot_name = ""
        for joint_id in range(self.model.njnt - 1, -1, -1):
            joint_name = mujoco.mj_id2name(self.model, \
                                           mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            robot_name = joint_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_joint_id = {robot_name: joint_id}
                self.robot2max_joint_id.update(robot2max_joint_id)
            prev_robot_name = robot_name
    def find_robot_actuators(self):
        prev_robot_name = ""
        for actuator_id in range(self.model.nu - 1, -1, -1):
            actuator_name = mujoco.mj_id2name(self.model, \
                                              mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
            robot_name = actuator_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_ctrl_id = {robot_name: actuator_id}
                self.robot2max_ctrl_id.update(robot2max_ctrl_id)
            prev_robot_name = robot_name
    def find_robot_cameras(self):
        prev_robot_name = ""
        for camera_id in range(self.model.ncam - 1, -1, -1):
            camera_name = mujoco.mj_id2name(self.model, \
                                            mujoco.mjtObj.mjOBJ_CAMERA, camera_id)
            robot_name = camera_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_camera_id = {robot_name: camera_id}
                self.robot2max_camera_id.update(robot2max_camera_id)
            prev_robot_name = robot_name
    def find_robot_sensors(self):
        prev_robot_name = ""
        for sensor_id in range(self.model.nsensor - 1, -1, -1):
            sensor_name = mujoco.mj_id2name(self.model, \
                                            mujoco.mjtObj.mjOBJ_SENSOR, sensor_id)
            robot_name = sensor_name.split('/')[0]
            if robot_name != prev_robot_name:
                robot2max_sensor_id = {robot_name: sensor_id}
                self.robot2max_sensor_id.update(robot2max_sensor_id)
            prev_robot_name = robot_name
    def find_robot_sites(self):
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

    def step(self):
        mujoco.mj_step(self.model, self.data)
        if self.gui:
            if self.gui_step_counter > 1.0 / self.timestep / self.gui_fps:
                self.viewer.sync()
                self.gui_step_counter = 0
            self.gui_step_counter += 1
        self.time += self.timestep

    def reset_simulation(self):
        pass

if __name__ == '__main__':
    xml_path_to_scene = "/home/ss21mipt/stellazh/ros_ws/src/stellazh-description/mjcf/scene.xml"
    xml_paths_to_robots = ["/home/ss21mipt/stellazh/ros_ws/src/stellazh-description/mjcf/stellazh.xml", "/home/ss21mipt/stellazh/ros_ws/src/stellazh-description/mjcf/roki.xml"]
    simulation = Simulation(xml_path_to_scene, xml_paths_to_robots)
    attachment_site = mujoco.mj_id2name(simulation.model, mujoco.mjtObj.mjOBJ_SITE, 2)
    print(simulation.model.nsensor)
    print(mujoco.mj_id2name(simulation.model, mujoco.mjtObj.mjOBJ_SENSOR, 57))
    while True:
        simulation.step()