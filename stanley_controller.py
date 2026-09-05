import math
class Stanley_Controller:
    def __init__(self, k_gain):
        self.k_gain = k_gain
        self.min_speed = 10

    def get_value(self, heading_error, crosstrack_error, speed):
        if (speed < self.min_speed):
            speed = self.min_speed
        return heading_error + math.atan2(self.k_gain * crosstrack_error, speed)