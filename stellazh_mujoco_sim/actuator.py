



class Actuator:
    def __init__(self, actuator_identificator, joint_identificator):
        self.actuator_id = actuator_identificator # int or str
        self.joint_id = joint_identificator # int or str
        self.state = []

    def disable_motor(self, actuator_id):
        pass

    def update(self, actuator_id):      # VSM зачем body_index 
        # self.state[actuator_id] = [position, velocity, forces, applied_torque]
        # return position, velocity, applied_torque
        pass
    
    def set_value(self, value, actuator_id, relative=False): 
        # set_position() For all types of actuators (position, force, ...)
        '''
        Control
        '''
        pass
    def set_scaled_value(self, value, relative, actuator_id): 
        # set_scaled_position() For all types of actuators (position, force, ...)
        self.set_value(self.convert_scaled_to_radiant(value, actuator_id), actuator_id,
                                                                    relative=relative)

    def reset_position(self, value, velocity, actuator_id): 
        # reset_position() For all types of actuators (position, force, ...)
        pass
    def reset_scaled_position(self, value, actuator_id): 
        # reset_scaled_position() For all types of actuators (position, force, ...)
        # sets position inside limits with a given position values in [-1, 1]
        self.reset_position(self.convert_scaled_to_radiant(value, actuator_id), 0, actuator_id)

    def get_state(self, actuator_id):
        state = self.state[actuator_id]
        return state
    def get_value(self, actuator_id): # get_position() For all types of actuators (position, force, ...)
        pass
    def get_scaled_value(self, actuator_id): 
        # get_scaled_position() For all types of actuators (position, force, ...)
        return self.convert_radiant_to_scaled(self.state[actuator_id][0], actuator_id)
    def get_velocity(self, actuator_id):
        return self.state[actuator_id][1]
    def get_scaled_velocity(self, actuator_id):
        return self.get_velocity(actuator_id) * 0.01
    def get_torque(self, actuator_id):
        value, velocity, forces, applied_torque = self.state[actuator_id]
        return applied_torque

    def convert_radiant_to_scaled(self, radiant_val, actuator_id):
        pass
    def convert_scaled_to_radiant(self, scaled_val, actuator_id):
        pass