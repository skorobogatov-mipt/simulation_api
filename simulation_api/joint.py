import mujoco


# Here we don't have disable_motor()
class PassiveJoint:
    def __init__(self, model, data, passive_joint_identificator):
        self.model = model
        self.data = data
        self.passive_joint_id = passive_joint_identificator # int or str
        self.state = []
    
    def update(self):      # VSM зачем body_index
        # self.state[actuator_id] = [position, velocity, forces, applied_torque]
        # return position, velocity, applied_torque
        passive_joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, self.passive_joint_id)
        position = self.data.joint(passive_joint_name).qpos 
        velocity = self.data.joint(passive_joint_name).qvel
        '''VSM Check it'''
        # forces = self.data.xfrc_applied[self.actuator_id] # TODO : this str is incorrect
        forces = None   # DIRTY HACK
        applied_torque = self.data.joint(passive_joint_name).qfrc_applied   # TODO : this str is incorrect
        self.state = [position, velocity, forces, applied_torque]
        # return position, velocity, forces, applied_torque

    def reset_position(self, position): 
        # reset_position() For all types of actuators (position, force, ...)
        passive_joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, self.passive_joint_id)
        self.data.joint(passive_joint_name).qpos = position
        self.data.joint(passive_joint_name).qvel = 0

    def reset_scaled_position(self, position): 
        # reset_scaled_position() For all types of actuators (position, force, ...)
        # sets position inside limits with a given position values in [-1, 1]
        self.reset_position(self.convert_scaled_to_radiant(position))

    def get_state(self):
        state = self.state
        return state
    def get_position(self): # get_position() 
        # For all types of actuators (position, force, ...)
        return self.state[0]
    def get_scaled_position(self): 
        # get_scaled_position() For all types of actuators (position, force, ...)
        return self.convert_radiant_to_scaled(self.get_position())
    def get_velocity(self):
        return self.state[1]
    def get_scaled_velocity(self):
        return self.get_velocity() * 0.01
    def get_torque(self):
        return self.state[3]

    def convert_radiant_to_scaled(self, radiant_pos):
        lowerLimit = self.model.jnt_range[self.passive_joint_id][0]
        upperLimit = self.model.jnt_range[self.passive_joint_id][1]
        mid_position = 0.5 * (lowerLimit + upperLimit)
        return 2 * (radiant_pos - mid_position) / (upperLimit - lowerLimit)
    def convert_scaled_to_radiant(self, scaled_pos):
        lowerLimit = self.model.jnt_range[self.passive_joint_id][0]
        upperLimit = self.model.jnt_range[self.passive_joint_id][1]
        mid_position = 0.5 * (lowerLimit + upperLimit)
        return scaled_pos * (upperLimit - lowerLimit) / 2 + mid_position
