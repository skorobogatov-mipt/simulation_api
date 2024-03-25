import mujoco



class JointSensor:
    def __init__(self, model, data, sensor_id, sensor_type):
        self.model = model
        self.data = data
        self.sensor_id = sensor_id
        self.sensor_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, self.sensor_id)
        self.sensor_type = self.model.sensor_type[sensor_id]
    def get_sensor_value(self):
        return self.data.sensor(self.sensor_name).data