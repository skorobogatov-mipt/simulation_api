from scipy import signal
import mujoco
import numpy as np


class PressureSensor:
    def __init__(self, model, data, pressure_sensor_id, cutoff, order):
        self.model = model
        self.data = data
        self.pressure_sensor_id = pressure_sensor_id
        self.site_id = self.model.sensor_objid[pressure_sensor_id]
        self.body_id = self.model.site_bodyid[self.site_id]
        self.body_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, \
                                      self.body_id)
        print(self.body_name)
        nyq = 240 * 0.5  # nyquist frequency from simulation frequency TODO: stop hardcode
        normalized_cutoff = cutoff / nyq  # cutoff freq in hz
        # self.filter_b, self.filter_a = signal.butter(order, normalized_cutoff, btype='low')
        self.filter_b, self.filter_a = signal.butter(1, 0.5, btype='low')
        self.filter_state = None
        self.reset()
        self.unfiltered = 0
        self.filtered = [0]

    def reset(self):
        self.filter_state = signal.lfilter_zi(self.filter_b, self.filter_a)

    def filter_step(self, unfiltered=None):
        if unfiltered is None:
            contact_force_sum = np.zeros(3)
            contact_force_count = 0
            cp = self.data.contact
            for i, ci in enumerate(cp):
                body1_id = self.model.geom_bodyid[ci.geom1]
                body2_id = self.model.geom_bodyid[ci.geom2]
                body1_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body1_id)
                body2_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body2_id)
                # joint1_id = self.model.body_jntadr[body1_id]
                # joint1_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint1_id)
                # joint2_id = self.model.body_jntadr[body2_id]
                # joint2_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint2_id)
                c_array = np.zeros(6, dtype=np.float64)
                mujoco.mj_contactForce(self.model, self.data, i, c_array)
                contact_force = c_array[:3]
                # print(f"linkName: {linkName}, jointName: {jointName}, positionOnB: {positionOnB}, contact_normal: {contact_normal}, friction: {friction}")
                # print(f"linkName: {linkName}, jointName: {jointName}, contact_force: {contact_force}, forces: {forces}") #, friction: {friction}")
                if body1_name == self.body_name or body2_name == self.body_name:
                    contact_force_sum += np.array(contact_force)
                    contact_force_count += 1
            if contact_force_count > 0: contact_force_sum = contact_force_sum / contact_force_count
            self.unfiltered = contact_force_sum[2]
            self.filtered, self.filter_state = signal.lfilter(self.filter_b, self.filter_a, [self.unfiltered],
                                                          zi=self.filter_state)

    def get_force(self):
        return max(self.unfiltered, 0), max(self.filtered[0], 0)
    def get_value(self, type):
        if type == "filtered":
            return max(self.filtered[0], 0)
        elif type == "raw":
            return max(self.unfiltered, 0)
        elif type == "binary":
            if self.unfiltered > 10:
                return 1
            return 0
        else:
            print(f"type '{type}' not know")