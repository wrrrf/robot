import utime

class Pid_Controller:
    def __init__(self, p_gain, i_gain, d_gain, actuator_max = 1000, actuator_min = -1000):
        self.p = 0
        self.i = 0
        self.d = 0
        self.total = self.p + self.i + self.d
        self.p_gain = p_gain
        self.i_gain = i_gain
        self.d_gain = d_gain
        self.previous_error = 0
        self.previous_time = -1
        self.act_max = actuator_max
        self.act_min = actuator_min

    def limit_intergrator(self, min, max):
        self.act_min = min
        self.act_max = max

    @micropython.native
    def reset_controller(self):
        self.p = 0
        self.d = 0
        self.i = 0
        hmm=1

    @micropython.native
    def update_vals(self, error) :
        self.p = error
        prev_i = self.i
        self.i += error
        predicted_val = self.i * self.i_gain + self.p * self.p_gain + self.d * self.d_gain
        if (predicted_val > self.act_max):
            self.i = prev_i
        elif (predicted_val < self.act_min):
            self.i = prev_i
        if (self.previous_time < 0):
            self.d = 0
        else:
            self.d = (self.previous_error - error)/((utime.ticks_diff(self.previous_time, utime.ticks_us()))/1000000)
        self.previous_time = utime.ticks_us()

    @micropython.native
    def get_value(self):
        self.total = self.p * self.p_gain + self.i * self.i_gain + self.d * self.d_gain
        return self.total