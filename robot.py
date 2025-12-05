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

    global_speed = 50

    rot = 0
    rot_expected = 0

    calculated_rot = 0

    pos = 0
    pos_expected = 0

    last_meas = 0

    last_inst = False
    done = False

    start_delay = 4000

    rot_offset = 0

    rot_lock = _thread.allocate_lock()

    def get_button(self):
        return self.button.value()

    def wait_for_button_press(self):
        while self.button.value() != 1:
            print(self.button.value)

    # def calc_rot(self):
    #     gz = self.imu.get_values()[5]
    #     time_between_meas = utime.ticks_diff(utime.ticks_us(), self.last_meas) / 1000000
    #     self.last_meas = utime.ticks_us()
    #     self.rot += gz * time_between_meas

    # def track_rot(self, duration = 5):
    #     self.last_meas = utime.ticks_us()
    #     end_time = time.time() + duration
    #     while end_time > time.time():
    #         self.calc_rot()
    #         print(round(self.rot, 2), self.imu.get_values()[5])

    # def run_steppers(self, speed):
    #     while self.stepper1.target_step != self.stepper1.current_step or self.stepper2.target_step != self.stepper2.current_step:
    #         self.stepper1.run()
    #         self.stepper2.run()
    #         utime.sleep_ms(delay_ms)

    def move_cm(self, cm):
        self.pos_expected += cm

    def move_grid(self, grid):
        self.move_cm(grid * 50)

    def turnLeft(self, degrees = 90):
        self.rot_expected -= degrees

    def turnRight(self, degrees = 90):
        self.rot_expected += degrees

    def disable_steppers(self):
        self.stepper1.disable()
        self.stepper2.disable()

    def run_bot(self):
        self.last_meas = utime.ticks_us()
        with self.rot_lock:
            rot_error = self.rot_expected - self.rot
            if abs(rot_error) < 360 - abs(rot_error):
                pass
            else:
                rot_error = (360-abs(rot_error)) * rot_error / abs(rot_error)
            #rot_error = min(rot_error, 360-rot_error, 360 - abs(rot_error))
        pos_error = self.pos_expected - self.pos
        count = 0
        while pos_error >= 1/self.steps_per_cm or rot_error >= 5/self.steps_per_degree:
            count += 1
            loop_start_time = utime.ticks_ms()
            with self.rot_lock:
                rot_error = self.rot_expected - self.rot
                if abs(rot_error) < 360 - abs(rot_error):
                    pass
                else:
                    rot_error = (360-abs(rot_error)) * -rot_error / abs(rot_error)
            pos_error = self.pos_expected - self.pos
            if abs(pos_error) >= 1/self.steps_per_cm:
                if pos_error > 0:
                    self.stepper1.next_step()
                    self.stepper2.next_step()
                    self.pos += 1/self.steps_per_cm
                elif pos_error < 0:
                    self.stepper1.next_step(-1)
                    self.stepper2.next_step(-1)
                    self.pos -= 1/self.steps_per_cm
            if abs(rot_error) >= 1/self.steps_per_degree:
                if rot_error < 0:
                    self.stepper1.next_step()
                    self.stepper2.next_step(-1)
                    self.calculated_rot -= 1/steps_per_degree
                elif rot_error > 0:
                    self.stepper1.next_step(-1)
                    self.stepper2.next_step()
                    self.calculated_rot += 1/steps_per_degree
            while self.global_speed == 0:
                pass
            # print("tick!")
            delay_time = utime.ticks_diff(utime.ticks_ms(), loop_start_time) * 1000
            # print(delay_time)
            if not self.done:
                utime.sleep_us(int(1/self.global_speed * 1000000) - delay_time)
        print("run_bot finished!")

    def monitor_rotation(self):
        imu_mag.last_meas = utime.ticks_us()
        imu_mag.mag_rot = imu_mag.get_mag_yaw_raw()
        imu_mag.rot = imu_mag.get_mag_yaw_raw()
        start_time = utime.ticks_ms() + self.start_delay
        while utime.ticks_diff(start_time, utime.ticks_ms()) > 0:
            imu_mag.get_rot()
            with self.rot_lock:
                self.rot = imu_mag.rot
        while not self.done:
            imu_mag.get_rot()
            with self.rot_lock:
                self.rot = (imu_mag.rot - self.rot_offset) % 360

    def test_run(self, speed = 50, duration = 5):
        end_time = time.time() + duration
        while end_time > time.time():
            stepper1.next_step()
            stepper2.next_step()
            utime.sleep_us(int(1/speed * 1000000))

    def estimate_steps(self, commands):
        total_steps = 0
        self.rot_offset = self.rot
        for command in commands:
            command_list = command.split(" ")
            if command_list[0] == "m" or command_list[0] == "b":
                distance = float(command_list[1])
                if len(command_list) >= 3 and command_list[2] == "c":
                    total_steps += self.steps_per_cm * distance
                else:
                    total_steps += self.steps_per_cm * distance * self.grid_size
            elif command_list[0] == "r" or command_list[0] == "l":
                if len(command_list) >= 2:
                    degrees = float(command_list[1])
                else:
                    degrees = 90
                total_steps += self.steps_per_degree * degrees

        return total_steps

    def calc_time_for_command(self, command):
        time_for_command = 0
        if command[0] == "m" or command[0] == "b":
            if len(command) >= 3 and command[2] == "c":
                time_for_command = self.steps_per_cm * float(command[1]) / self.global_speed
            else:
                time_for_command = self.steps_per_cm * float(command[1]) * 50 / self.global_speed
        elif command[0] == "l" or command[0] == "r":
            if len(command) >= 2:
                degrees = command[1]
            else:
                degrees = 90
            time_for_command = self.steps_per_degree * degrees / self.global_speed
        return time_for_command

    def execute_commands(self, commands, target_time):
        _thread.start_new_thread(self.monitor_rotation, ())
        steps = self.estimate_steps(commands)
        print(steps)
        time_end = utime.ticks_ms() + target_time * 1000
        self.global_speed = steps/target_time
        for i in range(len(commands)):
            command = commands[i]
            command_list = command.split(" ")

            if command_list[0] == "m":
                distance = float(command_list[1])

                if len(command_list) >= 3 and command_list[2] == "c":
                    self.move_cm(distance)
                    steps -= self.steps_per_cm * distance
                else:
                    self.move_grid(distance)
                    steps -= self.steps_per_cm * distance * self.grid_size

            elif command_list[0] == "b":
                distance = float(command_list[1]) * -1
                if len(command_list) >= 3 and command_list[2] == "c":
                    self.move_cm(distance)
                    steps -= self.steps_per_cm * distance
                else:
                    self.move_grid(distance)
                    steps -= self.steps_per_cm * distance * self.grid_size

            elif command_list[0] == "r":
                if len(command_list) >= 2:
                    degrees = float(command_list[1])
                else:
                    degrees = 90
                self.turnLeft(-1 * degrees)
                steps -= self.steps_per_degree * degrees
            elif command_list[0] == "l":
                if len(command_list) >= 2:
                    degrees = float(command_list[1])
                else:
                    degrees = 90
                self.turnLeft(degrees)
                steps -= self.steps_per_degree * degrees
            self.run_bot()
            time_left = utime.ticks_diff(time_end, utime.ticks_ms()) / 1000
            print(time_left)
            self.global_speed = steps/time_left
        self.done = True

        print("done executing_commands!")
