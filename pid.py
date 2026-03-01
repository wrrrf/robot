class PID:
    def __init__(p_gain, i_gain, d_gain, i_clamp_max = None, i_clamp_min = None, start_time = 0):
        self.p_gain = p_gain
        self.i_gain = i_gain
        self.d_gain = d_gain

        self.target = 0
        self.current = 0

        self.error = self.target-self.current
        self.previous_error = self.error

        self.previous_measurment_time = start_time
        self.current_measurement_time = start_time
        
        self.intergral = 0
        self.output = self.p_gain * self.error + self.i_gain * self.intergral + self.d_gain * self.derivative

    def update(new_pos, new_time):

        self.previous_error = self.error

        self.current = new_pos
        self.error = self.target-self.current

        self.intergral += self.error
        if (self.i_clamp_max != None and self.intergral > self.i_clamp_max):
            self.intergral = self.i_clamp_max
        elif (self.i_clamp_min != None and self.intergral < self.i_clamp_min):
            self.intergral = self.i_clamp_min

        self.derivative = (self.previous_error - self.error)/(self.previous_measurment_time-self.current_measurement_time)

        self.output = self.p_gain * self.error + self.i_gain * self.intergral + self.d_gain * self.derivative
        return self.output

    def get_pid():
        return self.output
        

    