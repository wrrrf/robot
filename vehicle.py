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
config_name = "ev.conf"

class Vehicle:
    def __init__(self, stepper1, stepper2, encoder1, encoder2, button_pin = 22, microsteps = 8, use_encoders = True):

        self.microsteps = microsteps
        self.stepper1 = stepper1
        self.stepper2 = stepper2
        self.encoder1 = encoder1
        self.encoder2 = encoder2

        self.distance_between_wheels = 15.5
        self.distance_between_encoders = 20
        self.steps_per_wheel_rotation = 200
        self.wheel_diameter = 7.3025

        self.steps_per_wheel_rotation *= self.microsteps
        self.steps_per_mm = self.steps_per_wheel_rotation / (math.pi * self.wheel_diameter)
        self.tracking = False

        self.x = 0
        self.y = 0
        self.angle = 0
        self.rotations = 0

        self.button = Pin(button_pin, Pin.IN, Pin.PULL_DOWN)

        self.config = {}

        try:
            with open("ev.conf") as config_file:
                for line in config_file.readlines():
                    if line.strip()[0] == "#":
                        pass
                    trimmed_line = line.split("#")[0]
                    if (len(trimmed_line) != 0):
                        key, value = trimmed_line.strip().split(":")
                        if (self.config.get(key) != None):
                            print(f'warning: {key} already exists\nvalue overriden: ({key}: {self.config.get(key)} -> {key}: {value})')
                        self.config[key] = value
        except OSError as e:
            if e == uerrno.ENOENT:
                print("warning: no config file found!")
            else:
                pint("warning: unexpected error while parsing config")

    def wait_for_button_press(self):
        try:
            button_pressed = False
            while not button_pressed:
                if self.button.value() == 1:
                    button_pressed = True
        except KeyboardInterrupt:
            pass

    def start_tracking(self):
        _thread.start_new_thread(self.track_position, ())

    def stop_tracking(self):
        self.tracking = False

    def track_position(self):
        print("tracking started!")

        self.tracking = True
        e1_counter = 0
        e2_counter = 0
        e1_distance_since_last_measurement = 0
        e2_distance_since_last_measurement = 0
        angle = 0

        while self.tracking:

            self.encoder1.update_pos()
            self.encoder2.update_pos()
            e1 = self.encoder1.get_cm_since_start()
            e2 = self.encoder2.get_cm_since_start()
            e1_distance_since_last_measurement = e1-e1_counter
            e2_distance_since_last_measurement = e2-e2_counter
            e1_counter = e1
            e2_counter = e2

            angle_new = (e1-e2)/ self.distance_between_encoders * float(self.config.get("encoder_rotation_offset"))
            angle_to_use = (angle + angle_new) / 2
            angle = angle_new

            # print(f'e1_distance: {e1_distance_since_last_measurement}')
            avg_distance = (e1_distance_since_last_measurement + e2_distance_since_last_measurement)/2
            # print(f'avg_dist: {avg_distance}')
            # print(f'cos stuffs: {math.cos(angle_to_use)}')

            self.x += math.cos(angle_to_use) * avg_distance
            self.y += math.sin(angle_to_use) * avg_distance
            self.angle = angle_new * 180/math.pi