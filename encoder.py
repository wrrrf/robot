from machine import ADC
import utime

class Encoder:
    def __init__(self, pin, rotation_allowance = 1000):
        self.pot = ADC(pin)
        self.pos = self.pot.read_u16()
        self.pos_degrees = 0
        self.rotations = 0
        self.last_reading = utime.ticks_us()
        self.rotation_allowance = rotation_allowance
        self.steps_since_start = 0
        self.start_offset_steps = 0

    def read_pot(self):
        return self.pot.read_u16()

    def update_pos(self):
        if self.pos + rotation_allowance > 65535 and self.read_pot() < self.pos:
            self.rotations += 360
        elif self.pos - rotation_allowance < 0 and self.read_pot() > self.pos:
            self.rotations += 360
        self.pos = self.read_pot()
        self.pos_degrees = self.pos * 360/65535
        self.steps_since_start = self.rotations * 200 + self.pos * 200/25535 - self.start_offset_steps

    def set_zero(self):
        self.start_offset_steps = self.steps_since_start
        self.steps_since_start -= self.start_offset_steps

    def get_pos(self):
        return self.steps_since_start