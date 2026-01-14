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
        
        self.rotation_offset_factor = 0.855744 * 1.00861
        self.linear_offset_factor = 100/107 * 140/143

        self.turn_acceleration = 200 * self.microsteps
        self.acceleration = 200 * self.microsteps
        self.command_delay = 0

        self.distance_between_encoders = 20.5
        self.encoder_turn_offset = 1
        self.encoder_arc_factor = self.distance_between_encoders/self.distance_between_wheels * self.encoder_turn_offset


    def reset_encoders(self):
        self.encoder1.set_zero()
        self.encoder2.set_zero()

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
        self.global_speed = 10
        num_steps = cm * self.steps_per_cm * self.linear_offset_factor
        max_speed = self.calc_max_speed(time_alotted, num_steps)
        distance_to_slow_down = 999999999
        distance_to_accelerate = 999999999
        loop_end_time = utime.ticks_us()
        for i in range(num_steps):
            # self.global_speed = 200
            if self.global_speed < max_speed and i < distance_to_accelerate:
                self.global_speed += self.acceleration * (1/(self.global_speed))
                if self.global_speed >= max_speed:
                    distance_to_slow_down = num_steps - i
                    distance_to_accelerate = i
            if self.global_speed > max_speed:
                self.global_speed = max_speed
            if i >=  distance_to_slow_down:
                self.global_speed -= self.acceleration * (1/(self.global_speed))
            if self.global_speed < 10:
                self.global_speed = 10 
            loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
            self.stepper1.next_step(dir)
            self.stepper2.next_step(dir)
            self.update_encoders()
            while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                pass
        if self.use_encoders:
            e1_done = False
            e2_done = False
            self.encoder1_expected += num_steps
            self.encoder2_expected += num_steps
            while not e2_done or not e1_done:
                loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
                self.update_encoders()
                if not e1_done:
                    if self.encoder1.get_cm_since_start() * self.steps_per_cm > self.encoder1_expected:
                        self.stepper1.next_step(0)
                    elif self.encoder1.get_cm_since_start() * self.steps_per_cm < self.encoder1_expected:
                        self.stepper1.next_step(1)
                    if abs(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected) < 1:
                        e1_done = True
                if not e2_done:
                    if self.encoder2.get_cm_since_start() * self.steps_per_cm > self.encoder2_expected:
                        self.stepper2.next_step(0)
                    elif self.encoder2.get_cm_since_start() * self.steps_per_cm < self.encoder2_expected:
                        self.stepper2.next_step(1)
                    if abs(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected) < 1:
                        e2_done = True
                while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                    pass
        
    def turn_right(self, degrees = 90, time_alotted = 1):
        steps_needed = degrees * self.steps_per_degree * self.rotation_offset_factor
        self.global_speed = 10
        max_speed = self.calc_max_speed(time_alotted, steps_needed, self.turn_acceleration)
        distance_to_slow_down = 999999999
        distance_to_accelerate = 999999999
        loop_end_time = utime.ticks_us()
        for i in range(steps_needed):
            if self.global_speed < max_speed and i < distance_to_accelerate:
                self.global_speed += self.turn_acceleration * (1/(self.global_speed))
                if self.global_speed >= max_speed:
                    distance_to_slow_down = steps_needed - i
                    distance_to_accelerate = i
            if self.global_speed > max_speed:
                self.global_speed = max_speed
            if i >=  distance_to_slow_down:
                self.global_speed -= self.turn_acceleration * (1/(self.global_speed))
            if self.global_speed < 10:
                self.global_speed = 10
            loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
            self.stepper1.next_step()
            self.stepper2.next_step(0)
            self.update_encoders()
            while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                pass
        if self.use_encoders:
            e1_done = False
            e2_done = False
            self.encoder1_expected += steps_needed * self.encoder_arc_factor
            self.encoder2_expected -= steps_needed * self.encoder_arc_factor
            while not e2_done or not e1_done:
                loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
                self.update_encoders()
                if not e1_done:
                    if self.encoder1.get_cm_since_start() * self.steps_per_cm > self.encoder1_expected:
                        self.stepper1.next_step(0)
                    elif self.encoder1.get_cm_since_start() * self.steps_per_cm < self.encoder1_expected:
                        self.stepper1.next_step(1)
                    if abs(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected) < 1:
                        e1_done = True
                if not e2_done:
                    if self.encoder2.get_cm_since_start() * self.steps_per_cm > self.encoder2_expected:
                        self.stepper2.next_step(0)
                    elif self.encoder2.get_cm_since_start() * self.steps_per_cm < self.encoder2_expected:
                        self.stepper2.next_step(1)
                    if abs(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected) < 1:
                        e2_done = True
                while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                    pass

    def move_grid(self, grids = 1, time_for_command = 1, dir = 1):
        self.move_cm(grids * self.grid_size, time_for_command, dir)
        #self.turn_right(grids * 1)

    def turn_left(self, degrees = 90, time_alotted = 1):
        steps_needed = degrees * self.steps_per_degree * self.rotation_offset_factor
        self.global_speed = 10
        max_speed = self.calc_max_speed(time_alotted, steps_needed, self.turn_acceleration)
        distance_to_slow_down = 999999999
        distance_to_accelerate = 999999999
        loop_end_time = utime.ticks_us()
        for i in range(steps_needed):
            if self.global_speed < max_speed and i < distance_to_accelerate:
                self.global_speed += self.turn_acceleration * (1/(self.global_speed))
                if self.global_speed >= max_speed:
                    distance_to_slow_down = steps_needed - i
                    distance_to_accelerate = i
            if self.global_speed > max_speed:
                self.global_speed = max_speed
            if i >=  distance_to_slow_down:
                self.global_speed -= self.turn_acceleration * (1/(self.global_speed))
            if self.global_speed < 10:
                self.global_speed = 10
            loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
            self.stepper1.next_step(0)
            self.stepper2.next_step()
            self.update_encoders()
            while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                pass
        if self.use_encoders:
            e1_done = False
            e2_done = False
            self.encoder1_expected -= steps_needed * self.encoder_arc_factor
            self.encoder2_expected += steps_needed * self.encoder_arc_factor
            while not e2_done or not e1_done:
                loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
                self.update_encoders()
                if not e1_done:
                    if self.encoder1.get_cm_since_start() * self.steps_per_cm > self.encoder1_expected:
                        self.stepper1.next_step(0)
                    elif self.encoder1.get_cm_since_start() * self.steps_per_cm < self.encoder1_expected:
                        self.stepper1.next_step(1)
                    if abs(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected) < 1:
                        e1_done = True
                if not e2_done:
                    if self.encoder2.get_cm_since_start() * self.steps_per_cm > self.encoder2_expected:
                        self.stepper2.next_step(0)
                    elif self.encoder2.get_cm_since_start() * self.steps_per_cm < self.encoder2_expected:
                        self.stepper2.next_step(1)
                    if abs(abs(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected)) < 1:
                        e2_done = True
                while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                    pass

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
                return distance * self.steps_per_cm * self.linear_offset_factor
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
                use_encoders = True
            elif command[2].lower in NO_STRINGS:
                use_encoders = False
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
        print("average_speed:", self.average_speed)
        end_time = utime.ticks_add(utime.ticks_ms(), int(target_time * 1000))
        self.reset_encoders()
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
            time_left = utime.ticks_diff(end_time, utime.ticks_ms())
            self.average_speed = steps_total / time_left * 1000
        
    