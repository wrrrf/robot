from machine import Pin, PWM
from yaqe import QuadratureEncoder
import utime
import math
from pid import Pid_Controller as PID
from filters import Alpha_Beta

class encoder_motor:
    def __init__(self, encoder_a, encoder_b, motor_a, motor_b, reverse = False, cpr = 200, sm_id = 0):
        self.motor_a = PWM(motor_a, freq = 300, duty_u16 = 0)
        self.motor_b = PWM(motor_b, freq = 300, duty_u16 = 0)
        self.encoder = QuadratureEncoder(sm_id, encoder_a)
        self.encoder_last_pos = 0
        self.time_of_last_measurement = utime.ticks_us();
        self.radians_per_tick = 2*math.pi/cpr
        self.target_speed = 0
        self.speed = 0
        self.pid = PID(10000, 750, 10, 65536, -65535)
        self.count = 0
        self.current_pos = 0
        self.duty = 0

        self.raw_speed = 0

        self.ab_filter = Alpha_Beta(0.5, 0.1)

    def update_speed(self):
        self.current_pos = self.encoder.get_count()
        current_time = utime.ticks_us()
        # print(f"current_pos: {current_pos}")
        speed = (self.current_pos - self.encoder_last_pos)*self.radians_per_tick/(utime.ticks_diff(current_time, self.time_of_last_measurement)) * 1000000
        self.encoder_last_pos = self.current_pos
        self.time_of_last_measurement = current_time
        # print(f"speed: {speed}")
        self.speed = self.ab_filter.apply_filter(speed)
        self.raw_speed = speed
        # print(self.speed, self.raw_speed)
        self.count += 1

    def get_speed(self):
        return self.speed

    def update(self):
        self.update_speed()
        error = self.target_speed - self.get_speed()
        self.pid.update_vals(error)
        duty_cycle = self.pid.get_value()
        duty_cycle = int(duty_cycle)
        if (duty_cycle > 65535):
            duty_cycle = 65535
        elif (duty_cycle < -65535):
            duty_cycle = -65535
        # print(f"duty cycle: {duty_cycle}")
        self.duty = duty_cycle
        if (duty_cycle > 0):
            self.motor_b.duty_u16(0)
            self.motor_a.duty_u16(duty_cycle)
        elif (duty_cycle < 0):
            self.motor_a.duty_u16(0)
            self.motor_b.duty_u16(abs(duty_cycle))
        else:
            self.motor_a.duty_u16(65536)
            self.motor_b.duty_u16(65536)

    def stop(self):
        self.motor_a.duty_u16(0)
        self.motor_b.duty_u16(0)

    def brake(self):
        self.motor_a.duty_u16(65535)
        self.motor_b.duty_u16(65535)

    def set_speed(self, speed):
        self.target_speed = speed
