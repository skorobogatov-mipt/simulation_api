from camera import Camera
from actuator import Actuator
from joint import Joint
from pressure_sensor import PressureSensor
from imu import Imu



class Robot:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.joints = []
        self.actuators = []
        self.cameras = []
        self.pressure_sensors = []
        self.imus = []

        # Define it from mjModel
        self.joint_names = []
        self.actuator_names = []
        self.camera_names = []
        self.pressure_sensor_names = []
        self.imu_names = []

        for i, name in enumerate(self.joint_names):
            self.joints[name] = Joint()
        for i, name in enumerate(self.actuator_names):
            self.actuators[name] = Actuator(self.joints[name])  # VSM. joint info should be inside actuator info
        for i, name in enumerate(self.camera_names):
            self.cameras[name] = Camera()
        for i, name in enumerate(self.pressure_sensor_names):
            self.pressure_sensors[name] = PressureSensor()
        for i, name in enumerate(self.imu_names):
            self.imus[name] = Imu()
    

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

    # Interaction with the robot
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
    
    # Interaction with robot's actuators and joints
    def get_joint_names(self):  # in ros_interface
        return list(self.joints.keys())
    def randomize_joints(self, torque_bounds, vel_bounds ):
        pass
    def set_joint_position(self, joint_name, position, scaled=False, relative=False):
        pass
    def reset_joint_to_position(self, joint_name, pos_in_rad, velocity=0):
        pass
    def reset_joints_to_init_pos(self):
        pass
    def get_joint_position(self, name):
        pass
    def convert_radiant_to_scaled(self, joint_name, radiant ):
        pass
    def convert_scaled_to_radiant(self, joint_name, scaled ):
        pass
    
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
    def get_sensor_force(self, sensor_name, filtered): # pressure_sensors
        pass

    # Interaction with robot's cameras
    def get_images_from_cameras(self): # in ros_interface
        pass

    # Applying forces to robot
    def apply_force(self, body_id, force, position):
        pass
    def apply_external_force_to_base(self, force):
        pass
    def apply_external_torque_to_base(self, torque):
        pass