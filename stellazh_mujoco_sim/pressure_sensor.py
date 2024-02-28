import signal
import mujoco



class PressureSensor:
    def __init__(self):
        pass
    # def __init__(self, model, data, name, site_index, body_index, cutoff, order):
    #     self.model = model
    #     self.data = data
    #     self.site_index = site_index
    #     # self.name = name
    #     if name in ["llb", "llf", "lrf", "lrb"]:
    #         self.name = "parallel_left_foot_link"
    #     elif name in ["rlb", "rlf", "rrf", "rrb"]:
    #         self.name = "parallel_right_foot_link"
    #     else:
    #         self.name = ""
    #     self.body_index = body_index
    #     nyq = 240 * 0.5  # nyquist frequency from simulation frequency
    #     normalized_cutoff = cutoff / nyq  # cutoff freq in hz
    #     self.filter_b, self.filter_a = signal.butter(order, normalized_cutoff, btype='low')
    #     self.filter_state = None
    #     self.reset()
    #     self.unfiltered = 0
    #     self.filtered = [0]

    def reset(self):
        # self.filter_state = signal.lfilter_zi(self.filter_b, self.filter_a)
        pass

    def filter_step(self, unfiltered=None):
        pass

    def get_force(self):
        return max(self.unfiltered, 0), max(self.filtered[0], 0)
    def get_value(self, type):
        pass