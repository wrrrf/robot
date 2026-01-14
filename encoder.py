from machine import ADC
import utime
import math

class Encoder:
    def __init__(self, pin, max_diff = 30000, direction = 1, wheel_diameter = 3.3):
        self.pot = ADC(pin)
        self.pos = self.pot.read_u16()
        self.pos_degrees = 0
        self.rotations = 0
        self.last_reading = utime.ticks_us()
        self.max_diff = max_diff
        self.degrees_since_start = 0
        self.start_offset_degrees = 0
        self.dir = direction
        self.wheel_diameter = 3.3
        self.cm_offset = 100/91.85 * 8/10

    def read_pot(self):
        if self.dir == 1:
            return self.pot.read_u16()
        else:
            return 65535 - self.pot.read_u16()

    def update_pos(self):
        pot_val = self.read_pot()
        if abs(self.pos - pot_val) > self.max_diff:
            if self.pos > pot_val:
                self.rotations += 1
            else:
                self.rotations -= 1
        self.pos = pot_val
        self.degrees_since_start = self.rotations * 360 + self.pos * 360 / 65535

    def set_zero(self):
        self.update_pos()
        self.start_offset_degrees = self.degrees_since_start

    def get_pos(self):
        return self.degrees_since_start - self.start_offset_degrees

    def get_cm_since_start(self):
        return self.get_pos() / 360 * self.wheel_diameter * math.pi * self.cm_offset