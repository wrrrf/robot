from stepper_driver import Stepper_2_Pin
import time
import utime
import math
import _thread
from machine import Pin
from encoder import Encoder

YES_STRINGS = ["on", "yes", "true"]
NO_STRINGS = ["off", "no", "false"]

class Robot:

    def __init__(self, stepper1, stepper2, encoder1_pin = 26, encoder2_pin = 27, button_pin = 22, microsteps = 1, use_encoders = True):
        self.stepper1 = stepper1
        self.stepper2 = stepper2
        self.button = Pin(button_pin, Pin.IN, Pin.PULL_DOWN)
        self.encoder1 = Encoder(encoder1_pin, direction = -1)
        self.encoder2 = Encoder(encoder2_pin)
        self.encoder1_expected = 0
        self.encoder2_expected = 0

        self.use_encoders = use_encoders

        self.microsteps = microsteps

        self.distance_between_wheels = 17.5

        self.steps_per_wheel_rotation = 200
        self.wheel_diameter = 7.2

        self.steps_per_wheel_rotation = self.steps_per_wheel_rotation * microsteps

        self.cm_per_rotation = math.pi * self.wheel_diameter
        self.steps_per_cm = self.steps_per_wheel_rotation / self.cm_per_rotation

        self.turn_circumfrence = self.distance_between_wheels * math.pi
        self.steps_per_degree = self.turn_circumfrence / 360 * self.steps_per_cm

        self.grid_size = 50

        self.global_speed = 200
        self.average_speed = 200
        
        self.rotation_offset_factor = 0.855744 * 1.00861 * (1440/(1440-32))
        self.linear_offset_factor = 100/107 * 140/143 * 150/148.5

        self.turn_acceleration = 200 * self.microsteps
        self.acceleration = 200 * self.microsteps
        self.command_delay = 0

        self.distance_between_encoders = 20.5
        self.encoder_turn_offset = 1440/(1440+27.02) * 1440/(1440 + 180 + 43) * (1440 + 180 + 10.2)/1440 * (1440 + 27.02)/1440
        self.encoder_arc_factor = self.distance_between_encoders/self.distance_between_wheels * self.encoder_turn_offset

        self.adjustment_speed = 30 * self.microsteps;

        self.x = 0
        self.y = 0
        self.angle = 0 # in radians

        self.x_target = 0
        self.y_target = 0
        self.angle_target = 0 # in radians

        self.stop_tracking = False
        self.ignore_large_deviations = True
        self.deviation_max = 2 # in cm

    def track_encoders(self):
        self.reset_encoders()
        count = 0
        while not self.stop_tracking:
            encoder1_previous = self.encoder1.get_cm_since_start()
            encoder2_previous = self.encoder2.get_cm_since_start()
            self.update_encoders()
            encoder1_change = self.encoder1.get_cm_since_start() - encoder1_previous
            encoder2_change = self.encoder2.get_cm_since_start() - encoder2_previous
            encoders_difference = encoder1_change-encoder2_change
            angle_change = self.steps_per_degree * encoders_difference * self.steps_per_cm * self.encoder_arc_factor * self.encoder_turn_offset
            distance_change = (encoder1_change + encoder2_change)/2
            self.x += distance_change * math.cos(self.angle)
            self.y += distance_change * math.sin(self.angle)
            self.angle += angle_change * math.pi/180
            count += 1
            if (count % 500 == 0):
                print(f"x: {self.x}\ny: {self.y}\nangle: {self.angle * 180 / math.pi}\ndistance_change: {distance_change}")

        self.stop_tracking = True

    def reset_encoders(self):
        self.encoder1.set_zero()
        self.encoder2.set_zero()
        self.encoder1_expected = 0
        self.encoder2_expected = 0

    def update_encoders(self):
        self.encoder1.update_pos()
        self.encoder2.update_pos()

    def calc_max_speed(self, time_for_instruction, distance, acceleration=None):
        b = time_for_instruction
        a = distance
        if acceleration == None:
            m = self.acceleration
        else:
            m = acceleration
        speed = m * (b - (b ** 2 - (4 * a)/m) ** 0.5) / 2
        while b ** 2 - (4 * a)/m <= 0:
            m+=1
            speed = m * (b - (b ** 2 - (4 * a)/m) ** 0.5) / 2
        return speed

    def get_button(self):
        return self.button.value()

    def wait_for_button_press(self):
        while self.button.value() != 1:
            pass

    def move_cm(self, cm = 10, time_alotted = 1, dir = 1):
        if (dir == 1):
            self.x_target += cm * math.cos(self.angle_target)
            self.y_target += cm * math.sin(self.angle_target)
        else:
            self.x_target -= cm * math.cos(self.angle_target)
            self.y_target -= cm * math.sin(self.angle_target)
        
    def turn_right(self, degrees = 90, time_alotted = 1):
        self.angle_target += 90 * math.pi / 180

    def move_grid(self, grids = 1, time_for_command = 1, dir = 1):
        self.move_cm(grids * self.grid_size, time_for_command, dir)

    def turn_left(self, degrees = 90, time_alotted = 1):
        self.angle_target -= 90 * math.pi/180

    def calc_min_time(self, distance, acceleration):
        time = (4 * distance / acceleration)**0.5
        return time

    def process_command(self, command):
        command = command.split(" ")
        if command[0] == "m" or command[0] == "b":
            if len(command) > 1:
                distance = float(command[1])
            else:
                distance = 1.00
            if len(command) > 2 and command[2] == "c":
                return distance * self.steps_per_cm
            else:
                return distance * 50 * self.steps_per_cm
        elif command [0] == "l" or command[0] == "r":
            if len(command) > 1:
                degrees = float(command[1])
            else:
                degrees = 90.0
            return degrees * self.steps_per_degree * self.rotation_offset_factor
        elif command[0] == "set" and command[1] == "encoders":
            if command[2].lower() in YES_STRINGS:
                self.use_encoders = True
            elif command[2].lower() in NO_STRINGS:
                self.use_encoders = False
            return 0

    def process_commands(self, commands, target_time):
        steps_total = 0
        command_distances = []
        for i in commands:
            steps = self.process_command(i)
            steps_total += steps
        for i in commands:
            steps = self.process_command(i)
            command_distances.append(steps)
        return steps_total, command_distances

    def execute_command(self, command, time_for_command):
        command = command.split(" ")
        if command[0] == "m":
            if len(command) > 1:
                distance = float(command[1])
            else:
                distance = 1.00
            if len(command) > 2 and command[2] == "c":
                self.move_cm(distance, time_for_command)
            else:
                self.move_grid(distance, time_for_command)
        elif command[0] == "b":
            if len(command) > 1:
                distance = float(command[1])
            else:
                distance = 1.00
            if len(command) > 2 and command[2] == "c":
                self.move_cm(distance, time_for_command, 0)
            else:
                self.move_grid(distance, time_for_command, 0)
        elif command[0] == "l":
            if len(command) > 1:
                degrees = float(command[1])
            else:
                degrees = 90.0
            self.turn_left(degrees, time_for_command)
        elif command[0] == "r":
            if len(command) > 1:
                degrees = float(command[1])
            else:
                degrees = 90.0
            self.turn_right(degrees, time_for_command)

    def execute_commands(self, commands, target_time):
        target_time -= (len(commands) * self.command_delay/1000)
        steps_total, command_distances = self.process_commands(commands, target_time)
        self.average_speed = steps_total/target_time
        end_time = utime.ticks_add(utime.ticks_ms(), int(target_time * 1000))
        self.reset_encoders()
        time_left = utime.ticks_diff(end_time, utime.ticks_ms())
        _thread.start_new_thread(self.track_encoders, ())
        for i in range(len(commands)):
            command = commands[i]
            time_for_command = command_distances[i] / self.average_speed
            min_time = self.calc_min_time(command_distances[i], self.acceleration)
            if time_for_command < min_time:
                calculated_time = time_for_command
                time_for_command = min_time
                time_left -= calculated_time - min_time
            self.execute_command(command, time_for_command)
            steps_total -= self.process_command(command)
            utime.sleep_ms(self.command_delay)
            time_left = utime.ticks_diff(end_time, utime.ticks_ms())
            self.average_speed = steps_total / time_left * 1000
        self.stop_tracking = True
        
    