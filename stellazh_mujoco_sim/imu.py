



class Imu:
    def __init__(self, model, data, imu_name, imu_id):
        self.model = model
        self.data = data
        self.imu_id = imu_id
        self.imu_name = imu_name

        pass
    def get_imu(self):
        local_lin_veloc = self.data.sensor(self.imu_name).data
        '''
        Better with globals
        '''
        '''
        sensor/⁠frameangvel
        sensor/⁠framelinvel
        sensor/⁠frameangacc
        sensor/⁠framelinacc
        '''