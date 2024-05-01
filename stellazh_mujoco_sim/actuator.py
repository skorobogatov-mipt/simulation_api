import mujoco



class Actuator:
    def __init__(self, model, data, ctrl_identificator, joint_identificator):
        self.model = model
        self.data = data
        self.ctrl_id = ctrl_identificator
        self.actuator_id = joint_identificator # int or str
        self.state = []
        self.control_type = 'position'
        self.control_dict = {"position": 0, "velocity": 1, "torque": 3} # "torque": 2 or 3
        self.control = self.control_dict[self.control_type]

    def disable_motor(self, actuator_id):
        pass

    def update(self):      # VSM зачем body_index 
        # self.state[actuator_id] = [position, velocity, forces, applied_torque]
        # return position, velocity, applied_torque
        actuator_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, self.actuator_id)
        position = self.data.joint(actuator_name).qpos 
        velocity = self.data.joint(actuator_name).qvel
        '''VSM Check it'''
        forces = self.data.xfrc_applied[self.actuator_id]   # TODO : this str is incorrect
        applied_torque = self.data.joint(actuator_name).qfrc_applied   # TODO : this str is incorrect
        self.state = [position, velocity, forces, applied_torque]
        # return position, velocity, forces, applied_torque
    
    def set_value(self, value, relative=False): 
        # set_position() For all types of actuators (position, force, ...)
        # Checking value
        if relative:
            value = value + self.state[self.control]
        # if value = position
        if self.control_type == "position":
            lowerLimit = self.model.jnt_range[self.actuator_id][0]
            upperLimit = self.model.jnt_range[self.actuator_id][1]
            value = min(upperLimit, max(lowerLimit, value))
        # if value = velocity
        if self.control_type == "velocity":
            lowerLimit = self.model.jnt_range[self.actuator_id][0] # lowest_velocity # TODO : this str is incorrect
            upperLimit = self.model.jnt_range[self.actuator_id][1] # highest_velocity # TODO : this str is incorrect
            value = min(upperLimit, max(lowerLimit, value))
        # if value = torque
        if self.control_type == "torque":
            lowerLimit = self.model.jnt_range[self.actuator_id][0] # lowest_torque # TODO : this str is incorrect
            upperLimit = self.model.jnt_range[self.actuator_id][1] # highest_torque # TODO : this str is incorrect
            value = min(upperLimit, max(lowerLimit, value))
        # Control
        self.data.ctrl[self.ctrl_id] = value

    def set_scaled_value(self, value, relative): 
        # set_scaled_position() For all types of actuators (position, force, ...)
        self.set_value(self.convert_scaled_to_radiant(value, self.control_type), relative=relative)


    def reset_position(self, position): 
        # reset_position() For all types of actuators (position, force, ...)
        actuator_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, self.actuator_id)
        # if value = position
        if self.control_type == "position":
            self.data.ctrl[self.ctrl_id] = position
            self.data.joint(actuator_name).qpos = position
            self.data.joint(actuator_name).qvel = 0
        # if value = velocity or torque
        else:
            self.data.ctrl[self.ctrl_id] = 0
            self.data.joint(actuator_name).qpos = position
            self.data.joint(actuator_name).qvel = 0

    def reset_scaled_position(self, position): 
        # reset_scaled_position() For all types of actuators (position, force, ...)
        # sets position inside limits with a given position values in [-1, 1]
        self.reset_position(self.convert_scaled_to_radiant(position, "position"))


    def get_state(self):
        state = self.state
        return state
    def get_position(self): # get_position() For all types of actuators (position, force, ...)
        return self.state[0]
    def get_scaled_position(self): 
        # get_scaled_position() For all types of actuators (position, force, ...)
        return self.convert_radiant_to_scaled(self.get_position(), "position")
    def get_velocity(self):
        return self.state[1]
    def get_scaled_velocity(self):
        return self.get_velocity() * 0.01
    def get_torque(self):
        return self.state[3]
    def get_target_value(self):
        return self.data.ctrl[self.ctrl_id]
        
    def convert_radiant_to_scaled(self, radiant_val, control_type):
        # if value = position
        if control_type == "position":
            lowerLimit = self.model.jnt_range[self.actuator_id][0]
            upperLimit = self.model.jnt_range[self.actuator_id][1]
            mid_position = 0.5 * (lowerLimit + upperLimit)
            return 2 * (radiant_val - mid_position) / (upperLimit - lowerLimit)
        # if value = velocity
        if control_type == "velocity":
            lowerLimit = self.model.jnt_range[self.actuator_id][0] # lowest_velocity # TODO : this str is incorrect
            upperLimit = self.model.jnt_range[self.actuator_id][1] # hishest_velocity # TODO : this str is incorrect
            mid_velocity = 0.5 * (lowerLimit + upperLimit)
            return 2 * (radiant_val - mid_velocity) / (upperLimit - lowerLimit)        # if value = torque
        # if value = torque
        lowerLimit = self.model.jnt_range[self.actuator_id][0] # lowest_torque # TODO : this str is incorrect
        upperLimit = self.model.jnt_range[self.actuator_id][1] # hishest_torque # TODO : this str is incorrect
        mid_torque = 0.5 * (lowerLimit + upperLimit)
        return 2 * (radiant_val - mid_torque) / (upperLimit - lowerLimit)
    
    def convert_scaled_to_radiant(self, scaled_val, control_type):
        # helper method to convert to scaled position for this joint using min max scaling
        # if value = position
        if control_type == "position":
            lowerLimit = self.model.jnt_range[self.actuator_id][0]
            upperLimit = self.model.jnt_range[self.actuator_id][1]
            mid_position = 0.5 * (lowerLimit + upperLimit)
            return scaled_val * (upperLimit - lowerLimit) / 2 + mid_position
        # if value = velocity
        if control_type == "velocity":
            lowerLimit = self.model.jnt_range[self.actuator_id][0] # lowest_velocity # TODO : this str is incorrect
            upperLimit = self.model.jnt_range[self.actuator_id][1] # hishest_velocity # TODO : this str is incorrect
            mid_velocity = 0.5 * (lowerLimit + upperLimit)
            return scaled_val * (upperLimit - lowerLimit) / 2 + mid_velocity
        # if value = torque
        lowerLimit = self.model.jnt_range[self.actuator_id][0] # lowest_torque # TODO : this str is incorrect
        upperLimit = self.model.jnt_range[self.actuator_id][1] # hishest_torque # TODO : this str is incorrect
        mid_torque = 0.5 * (lowerLimit + upperLimit)
        return scaled_val * (upperLimit - lowerLimit) / 2 + mid_torque
        