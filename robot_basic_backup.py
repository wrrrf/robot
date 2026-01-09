from stepper_driver import Stepper_2_Pin
import imu_mag
import time
import utime
import math
import _thread
from machine import Pin

class Robot:

    def __init__(self, stepper1, stepper2, button_pin = 22):
        self.stepper1 = stepper1
        self.stepper2 = stepper2
        self.button = Pin(button_pin, Pin.IN, Pin.PULL_DOWN)

    distance_between_wheels = 17.5
    steps_per_wheel_rotation = 200
    wheel_diameter = 7.2

    cm_per_rotation = math.pi * wheel_diameter
    steps_per_cm = steps_per_wheel_rotation / cm_per_rotation

    turn_circumfrence = distance_between_wheels * math.pi
    steps_per_degree = turn_circumfrence / 360 * steps_per_cm

    grid_size = 50

    global_speed = 200
    
    rotation_offset_factor = 0.855744 * 1.00861
    linear_offset_factor = 100/107

    def get_button(self):
        return self.button.value()

    def wait_for_button_press(self):
        while self.button.value() != 1:
            pass

    def move_cm(self, cm = 10, dir = 1):
        for i in range(cm * self.steps_per_cm * self.linear_offset_factor):
            loop_end_time = utime.ticks_add(utime.ticks_us(), int(1/self.global_speed * 1000000)) 
            self.stepper1.next_step(dir)
            self.stepper2.next_step(dir)
            utime.sleep_us(utime.ticks_diff(loop_end_time, utime.ticks_us()))

    def turn_right(self, degrees = 90):
        steps_needed = degrees * self.steps_per_degree * self.rotation_offset_factor
        for i in range(steps_needed):
            loop_end_time = utime.ticks_add(utime.ticks_us(), int(1/self.global_speed * 1000000)) 
            self.stepper1.next_step()
            self.stepper2.next_step(0)
            utime.sleep_us(utime.ticks_diff(int(loop_end_time), utime.ticks_us()))

    def move_grid(self, grids = 1, dir = 1):
        self.move_cm(grids * self.grid_size, dir)
        #self.turn_right(grids * 1)

    def turn_left(self, degrees = 90):
        steps_needed = degrees * self.steps_per_degree * self.rotation_offset_factor
        for i in range(steps_needed):
            loop_end_time = utime.ticks_add(utime.ticks_us(), int(1/self.global_speed * 1000000)) 
            self.stepper1.next_step(0)
            self.stepper2.next_step()
            utime.sleep_us(utime.ticks_diff(loop_end_time, utime.ticks_us()))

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

    def process_commands(self, commands):
        steps_total = 0
        for i in commands:
            steps = self.process_command(i)
            steps_total += steps
        return steps_total

    def execute_command(self, command):
        command = command.split(" ")
        if command[0] == "m":
            if len(command) > 1:
                distance = float(command[1])
            else:
                distance = 1.00
            if len(command) > 2 and command[2] == "c":
                self.move_cm(distance)
            else:
                self.move_grid(distance)
        elif command[0] == "b":
            if len(command) > 1:
                distance = float(command[1])
            else:
                distance = 1.00
            if len(command) > 2 and command[2] == "c":
                self.move_cm(distance, 0)
            else:
                self.move_grid(distance, 0)
        elif command[0] == "l":
            if len(command) > 1:
                degrees = float(command[1])
            else:
                degrees = 90.0
            self.turn_left(degrees)
        elif command[0] == "r":
            if len(command) > 1:
                degrees = float(command[1])
            else:
                degrees = 90.0
            self.turn_right(degrees)
    
    def execute_commands(self, commands, target_time):
        steps_total = self.process_commands(commands)
        self.global_speed = steps_total/target_time
        end_time = utime.ticks_add(utime.ticks_ms(), int(target_time * 1000))
        for command in commands:
            self.execute_command(command)
            steps_total -= self.process_command(command)
            time_left = utime.ticks_diff(end_time, utime.ticks_ms())
            self.global_speed = steps_total / time_left * 1000
        
    