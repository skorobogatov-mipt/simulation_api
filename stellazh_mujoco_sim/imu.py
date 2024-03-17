import mujoco



class Imu:
    def __init__(self, model, data, imu_ids):
        self.model = model
        self.data = data
        self.accel_name = tuple( imu_ids["accel"].keys() ) [0]
        self.accel_id = imu_ids["accel"][self.accel_name]
        self.gyro_name = tuple( imu_ids["gyro"].keys() ) [0]
        self.gyro_id = imu_ids["gyro"][self.gyro_name]
        self.quat_name = tuple( imu_ids["quat"].keys() ) [0]
        self.quat_id = imu_ids["quat"][self.quat_name]
        self.site_id = self.model.sensor_objid[self.accel_id]
        
    def get_imu(self):
        linear_acceleration = self.data.sensor(self.accel_name).data
        angular_velocity = self.data.sensor(self.gyro_name).data
        orientation = self.data.sensor(self.quat_name).data
        return orientation, angular_velocity, linear_acceleration
        '''
        Better with globals
        '''
        '''
        sensor/⁠frameangvel
        sensor/⁠framelinvel
        sensor/⁠frameangacc
        sensor/⁠framelinacc
        '''