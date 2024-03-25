from robot import Robot
import mujoco
from dm_control import mjcf
from dm_control import mujoco
import PIL.Image

class Simulation:
    def __init__(self, xml_path_to_scene, xml_paths_to_robots, gui=True, gravity=True):
        self.xml_path_to_scene = xml_path_to_scene
        self.xml_paths_to_robots = xml_paths_to_robots
        self.gui = gui
        self.gravity = gravity
        self.num_robot = len(xml_paths_to_robots)
        # self.robot_names
        self.robots = []
        self.physics = None
        self.model = None
        self.data = None
        self.arena = None
        '''
        Important to pause simulation while load_models() is running
        '''
        
        self.load_models()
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
        self.add_robots()
        self.arena.worldbody.add('light', name='main_light', pos='0 0 1.5', dir='0 0 -1', directional='true')
        self.arena.worldbody.add('geom', name='floor', size='0 0 0.05', type='plane', material='groundplane')
        self.physics = mjcf.Physics.from_mjcf_model(self.arena)
        print("Y")
        self.model = self.physics.model
        print("Z")
        self.data = self.physics.data
        mujoco.mj_saveLastXML("output.xml", self.model._model)
        # self.renderer = mujoco.Renderer(self.model)

        if self.gui:
            PIL.Image.fromarray(self.physics.render())
        #     self.viewer = mujoco.viewer.launch_passive(self.arena, self.data)#, key_callback=self.handle_gui)
        print("BEFORE GRAVITY")
        if self.gravity:
           self.model.opt.gravity = (0, 0, -9.81)
        pass
    def get_model_params(self):
        return self.arena.njnt, self.arena.nsite, self.arena.nu, self.arena.nsensor, self.arena.nq, self.arena.nv, self.arena.nu, self.arena.na, self.arena.nbody
    def add_robots(self, physics_active=True):
        for i, robot_path in enumerate(self.xml_paths_to_robots):
            robot = mjcf.from_path(robot_path)
            spawn_pos = (0.0, 0.0, 0.8)
            site_name = "attachment_site_" + str(i)
            spawn_site = self.arena.worldbody.add('site', name=site_name, pos=spawn_pos, quat="1. 0. 0. 1.")
            spawn_site.attach(robot).add('freejoint', name='floating_base_joint')

    def step(self):
        # handle_gui
        # step_cameras
        # step_pressure_filters
        pass

    def reset_simulation(self):
        pass

if __name__ == '__main__':
    xml_path_to_scene = "/home/ss21mipt/stellazh/ros_ws/src/stellazh-description/mjcf/scene.xml"
    xml_paths_to_robots = ["/home/ss21mipt/stellazh/ros_ws/src/stellazh-description/mjcf/stellazh.xml", "/home/ss21mipt/stellazh/ros_ws/src/stellazh-description/mjcf/roki.xml"]
    simulation = Simulation(xml_path_to_scene, xml_paths_to_robots)