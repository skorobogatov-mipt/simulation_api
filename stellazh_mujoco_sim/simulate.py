from robot import Robot

class Simulation:
    def __init__(self, xml_path=None):
        self.num_robot
        self.robot_names
        self.robots = []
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
        # add_robots()
        pass
    def add_robots(self, physics_active=True):
        for i, name in enumerate(self.robot_names):
            self.robots[name] = Robot() # what arguments

    def step(self):
        # handle_gui
        # step_cameras
        # step_pressure_filters
        pass

    def reset_simulation(self):
        pass
