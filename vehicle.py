from stepper_driver import Stepper_2_Pin
import time
import utime
import math
import _thread
import rp2
from machine import Pin
from encoder import Encoder
from pid import Pid_Controller as PID
from stanley_controller import Stanley_Controller as Stanley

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
        self.steps_per_cm = self.steps_per_wheel_rotation / (math.pi * self.wheel_diameter)
        self.tracking = False

        self.x = 0
        self.y = 0
        self.angle = 0
        self.rotations = 0

        self.target_x = 0
        self.target_y = 0

        self.velocity = 0
        self.ang_velocity = 0

        self.button = Pin(button_pin, Pin.IN, Pin.PULL_DOWN)

        self.config = {}

        self.target_turn_rate = 0 #in rad/s
        self.target_speed = 0 # in cm/s

        self.stepper1.steps_per_cm = self.steps_per_cm
        self.stepper2.steps_per_cm = self.steps_per_cm
        print(f"steps_per_cm: {self.steps_per_cm}")

        self.run_allowance = 0.25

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
        self.x = 0
        self.y = 0
        self.encoder1.set_zero()
        self.encoder2.set_zero()
        _thread.start_new_thread(self.__track_position, ())

    def stop_tracking(self):
        self.tracking = False

    def __track_position(self):
        print("tracking started!")

        self.tracking = True
        e1_counter = 0
        e2_counter = 0
        e1_distance_since_last_measurement = 0
        e2_distance_since_last_measurement = 0
        angle = 0

        time_of_last_measurement = utime.ticks_us()
        time_of_current_measurement = utime.ticks_us()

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

            self.x += math.sin(angle_to_use) * avg_distance
            self.y += math.cos(angle_to_use) * avg_distance
            

            time_of_current_measurement = utime.ticks_us()
            time_between_measurements = (utime.ticks_diff(time_of_current_measurement, time_of_last_measurement) / 1000000)
            self.ang_velocity = (angle_new - self.angle)/time_between_measurements
            self.velocity = avg_distance/time_between_measurements
            time_of_last_measurement = time_of_current_measurement
            self.angle = -angle_new % (2 * math.pi)
            if (self.angle > math.pi):
                self.angle = -(math.pi - self.angle % (math.pi))

    def set_speed(self, speed): #in cm/s
        print(f"speed: {speed}")
        self.stepper1.set_speed(speed - self.distance_between_wheels/2 * self.target_turn_rate/2)
        self.stepper2.set_speed(speed + self.distance_between_wheels/2 * self.target_turn_rate/2)
        self.target_speed = speed

    # def set_speed(self, speed): #in cm/s
    #     print(f"speed: {speed}")
    #     self.stepper1.set_speed(speed)
    #     self.stepper2.set_speed(speed)
    #     self.target_speed = speed

    def set_turn(self, turn_rate):
        self.target_turn_rate = turn_rate
        self.stepper1.set_speed(self.target_speed - self.distance_between_wheels/2 * self.target_turn_rate/2)
        print(f"turn_diff_stepper_1: {self.distance_between_wheels/2 * self.target_turn_rate/2}")
        self.stepper2.set_speed(self.target_speed + self.distance_between_wheels/2 * self.target_turn_rate/2)

    def set_target(self, x, y):
        self.target_x = x
        self.target_y = y

    def get_desired_distance(self, time, distance, o_factor, max_time):
        if time > max_time:
            time = max_time
        return -(1/3) * o_factor * time ** 3 + (1/2) * o_factor * max_time * time ** 2

    def get_crosstrack_error(self, x1, y1, x2, y2, posx, posy, distance_since_start):
        if (x1 - x2 == 0):
            # print(f"crosstrack: {x1 - posx}")
            return x1 - posx
        slope = (y1 - y2)/(x1 - x2)
        error = (slope*posx - posy + (-slope * x1 + y1))/math.sqrt(slope ** 2 + 1)
        # print(f"crosstrack: {error}")
        return error

    def get_heading_error(self, x1, y1, x2, y2):
        desired_angle = math.atan2((y2-y1), (x2-x1)) - math.pi / 2
        # print(f"x1, y1, x2, y2: {x1, y1, x2, y2}")
        # print(f"desired_angle: {desired_angle}")
        return desired_angle - self.angle

    def run_to_target(self, time):
        self.stepper1.stepper_on(1)
        self.stepper2.stepper_on(1)
        pid_controller = PID(3, 0.2, 0.05, 100, -100);
        stanley_controller = Stanley(1)
        distance = math.sqrt((self.target_x - self.x) ** 2 + (self.target_y - self.y) ** 2)
        o_factor = 6 * distance / time ** 3
        start_time = utime.ticks_us()
        end_time = utime.ticks_add(start_time, int(time * 1000000.0))
        current_time = utime.ticks_us()
        start_x = self.x
        start_y = self.y
        distance_since_start = math.sqrt( (self.x - start_x) ** 2 + (self.y - start_y) ** 2 )
        max_speed = -1
        count = 0
        while (utime.ticks_diff(utime.ticks_add(end_time, int(self.run_allowance * 1000000)), current_time) >= 0):
            target_distance = self.get_desired_distance((current_time-start_time) / 1000000, distance, o_factor, time)
            error = target_distance - distance_since_start
            pid_controller.update_vals(error)
            speed = pid_controller.get_value()
            heading_error = self.get_heading_error(start_x, start_y, self.target_x, self.target_y)
            crosstrack_error = self.get_crosstrack_error(start_x, start_y, self.target_x, self.target_y, self.x, self.y, distance_since_start)
            turn = stanley_controller.get_value(heading_error, crosstrack_error, self.target_speed)
            print(f"type_speed: {type(speed)}")
            self.set_speed(speed)
            self.set_turn(turn)
            print(f"turn: {turn}")
            print(f"current_angle: {self.angle}")
            print(f"heading_error: {heading_error}")
            print(f"crosstrack: {crosstrack_error}")
            # print(f"speed: {speed}")
            print(f"time: {utime.ticks_diff(utime.ticks_us(), start_time)/1000000}")
            print(f"x, y: {self.x, self.y}")
            distance_since_start = math.sqrt( (self.x - start_x) ** 2 + (self.y - start_y) ** 2 )
            current_time = utime.ticks_us()
            utime.sleep_ms(10)
            count += 1
        
        print(f"ended at: {self.x, self.y}")
        self.set_speed(0)
        self.set_turn(0)

    def exit(self):
        self.stepper1.stepper_on(0)
        self.stepper2.stepper_on(0)
        self.stop_tracking()

        
            

