


# Here we don't have disable_motor()
class PassiveJoint:
    def __init__(self, passive_joint_identificator):
        self.passive_joint_id = passive_joint_identificator # int or str
        self.state = []
    
    def update(self, passive_joint_id):      # VSM зачем body_index
        pass

    def set_position(self, position, passive_joint_id, relative=False): 
        # set_position() For all types of actuators (position, force, ...)
        pass
    def set_scaled_position(self, position, relative, passive_joint_id): 
        # set_scaled_position() For all types of actuators (position, force, ...)
        self.position(self.convert_scaled_to_radiant(position, passive_joint_id),
                                            passive_joint_id, relative=relative)

    def reset_position(self, position, velocity, passive_joint_id): 
        # reset_position() For all types of actuators (position, force, ...)
        pass
    def reset_scaled_position(self, position, passive_joint_id): 
        # reset_scaled_position() For all types of actuators (position, force, ...)
        # sets position inside limits with a given position values in [-1, 1]
        self.reset_position(self.convert_scaled_to_radiant(position, passive_joint_id),
                                                            0, passive_joint_id)

    def get_state(self, passive_joint_id):
        state = self.state[passive_joint_id]
        return state
    def get_position(self, passive_joint_id): # get_position() 
        # For all types of actuators (position, force, ...)
        return self.state[passive_joint_id][0]
    def get_scaled_position(self, passive_joint_id): 
        # get_scaled_position() For all types of actuators (position, force, ...)
        return self.convert_radiant_to_scaled(self.state[passive_joint_id][0], passive_joint_id)
    def get_velocity(self, passive_joint_id):
        return self.state[passive_joint_id][1]
    def get_scaled_velocity(self, passive_joint_id):
        return self.get_velocity(passive_joint_id) * 0.01
    def get_torque(self, passive_joint_id):
        position, velocity, forces, applied_torque = self.state[passive_joint_id]
        return applied_torque

    def convert_radiant_to_scaled(self, radiant_pos, passive_joint_id):
        pass
    def convert_scaled_to_radiant(self, scaled_pos, passive_joint_id):
        pass
