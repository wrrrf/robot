from machine import I2C, Pin
import utime
import math

I2C_POS_ADDR = 0x0c
I2C_POS_LEN = 2

class Encoder:
    def __init__(self, sda, scl, dir_pin, max_diff = 2048, direction = 1, wheel_diameter = 3.25, resolution = 4096, i2c_id=0, fake = False):
        self.fake = fake
        if not self.fake:
            self.i2c = I2C(sda = sda, scl = scl, freq = 400000, id=i2c_id)
            self.resolution = resolution
            self.addr=self.i2c.scan()[0]
            self.pos = self.read_i2c()
            self.pos_degrees = 0
            self.rotations = 0
            self.last_reading = utime.ticks_us()
            self.max_diff = max_diff
            self.degrees_since_start = 0
            self.start_offset_degrees = 0
            self.dir = direction
            self.dir_pin = Pin(dir_pin, Pin.OUT)
            self.wheel_diameter = 3.662
            self.cm_offset = 137.3/151.185 #actual/desired
            if self.dir == 1:
                self.dir_pin.low()
            else:
                self.dir_pin.high()

    def read_i2c(self):
        if not self.fake:
            return int.from_bytes(self.i2c.readfrom_mem(self.addr, I2C_POS_ADDR, I2C_POS_LEN))
        return 0

    def update_pos(self):
        if not self.fake:
            i2c_val = self.read_i2c()
            if abs(self.pos - i2c_val) > self.max_diff:
                if(self.pos > i2c_val):
                    self.rotations += 1
                else:
                    self.rotations -= 1
            self.pos = i2c_val
            self.degrees_since_start = self.rotations * 360 + self.pos * 360 / self.resolution

    def set_zero(self):
        if not self.fake:
            self.update_pos()
            self.start_offset_degrees = self.degrees_since_start

    def get_pos(self):
        if not self.fake:
            return self.degrees_since_start - self.start_offset_degrees
        return 0

    def get_cm_since_start(self):
        if not self.fake:
            return self.get_pos() / 360 * self.wheel_diameter * math.pi * self.cm_offset
        return 0