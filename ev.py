from stepper_driver import Stepper_2_Pin
import time
import utime
import math
import _thread
import rp2
from machine import Pin
from encoder import Encoder
from pid import Pid_Controller as PID

YES_STRINGS = ["on", "yes", "true"]
NO_STRINGS = ["off", "no", "false"]

class Ev:
    def __init__(self, stepper1, stepper2, encoder1, encoder2, button_pin = 22, microsteps = 8, use_encoders = True):

        self.microsteps = microsteps
        self.stepper1 = stepper1
        self.stepper2 = stepper2
        self.encoder1 = encoder1
        self.encoder2 = encoder2

        self.distance_between_wheels = 15.5
        self.distance_between_encoders = 20.5
        self.steps_per_wheel_rotation = 200
        self.wheel_diameter = 7.3025

        self.steps_per_wheel_rotation *= self.microsteps
        self.steps_per_mm = self.steps_per_wheel_rotation / (math.pi * self.wheel_diameter)
        self.track_position = False

        self.x = 0
        self.y = 0
        self.angle

    def start_tracking(self):
        _thread.start_new_thread(self.track_position, ())

    def stop_tracking(self):
        self.track_position = False

    def track_position(self):

        self.track_position = True
        e1_counter = 0
        e2_counter = 0
        e1_distance_since_last_measurement = 0
        e2_distance_since_last_measurement = 0
        angle = 0

        while self.track_position:

            encoder1.update_pos()
            encoder2.update_pos()
            e1 = encoder1.get_cm_since_start()
            e2 = encoder2.get_cm_since_start()
            e1_distance_since_last_measurement = e1-e1_counter
            e2_distance_since_last_measurement = e2-e2_counter
            e1_counter = e1
            e2_counter = e2

            angle_new = math.atan2(e1-e2, self.distance_between_encoders)
            angle_to_use = (angle + angle_new) / 2
            angle = angle_new
            
            avg_distance = (e1_distance_since_last_measurement + e2_distance_since_last_measurement)/2

            self.x += cos(angle_to_use) * avg_distance
            self.y += sin(angle_to_use) * avg_distance
            self.angle = angle