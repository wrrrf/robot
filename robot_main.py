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

class Robot:

    def __init__(self, stepper1, stepper2, encoder1, encoder2, button_pin = 22, microsteps = 1, use_encoders = True):
        self.stepper1 = stepper1
        self.stepper2 = stepper2
        self.button = Pin(button_pin, Pin.IN, Pin.PULL_DOWN)
        self.encoder1 = encoder1
        self.encoder2 = encoder2
        self.encoder1_expected = 0
        self.encoder2_expected = 0

        self.use_encoders = use_encoders

        self.microsteps = microsteps

        self.distance_between_wheels = 15.5

        self.steps_per_wheel_rotation = 200
        
        self.wheel_diameter = 7.3025

        self.steps_per_wheel_rotation = self.steps_per_wheel_rotation * microsteps

        self.cm_per_rotation = math.pi * self.wheel_diameter
        self.steps_per_cm = self.steps_per_wheel_rotation / self.cm_per_rotation

        self.turn_circumfrence = self.distance_between_wheels * math.pi
        self.steps_per_degree = self.turn_circumfrence / 360 * self.steps_per_cm

        self.grid_size = 50

        self.global_speed = 200
        self.average_speed = 200
        
        self.rotation_offset_factor = 2160/(2160 + 8)
        self.linear_offset_factor = 1

        self.turn_acceleration = 800 * self.microsteps
        self.acceleration = 800 * self.microsteps
        self.target_acceleration = 400 * self.microsteps
        self.command_delay = 0

        self.distance_between_encoders = 20.5
        self.encoder_turn_offset = 2160/(2160 + 75.9637565321) * 2160/(2160+5) * 2160/(2160 + 7.5) * 2160/(2160 + 9.6) * 2160/(2160-45) * 2160/(2160+10)
        self.encoder_linear_offset = 1
        self.encoder_arc_factor = self.distance_between_encoders/self.distance_between_wheels * self.encoder_turn_offset

        self.adjustment_speed = 100 * self.microsteps;
        self.adjustment_percent_of_max_speed = 0.20
        self.moving_adjustment_percent_of_max_speed = 0.05

        self.stop_tracking = False
        self.ignore_large_deviations = False
        self.deviation_max = 2 # in cm

        self.max_speed = 1000 * self.microsteps

        self.encoder1_last_command = 0
        self.encoder2_last_command = 0

        self.control_loop_speed = 200

        self.x = 0
        self.y = 0
        self.rot = 0

    def track_encoders(self):
        self.reset_encoders()
        while not self.stop_tracking:
            self.update_encoders()
        self.stop_tracking = True

    @micropython.native
    def track_position(self):
        self.reset_encoders()
        left_encoder_prev = 0
        right_encoder_prev = 0
        count = 0
        start_time = utime.ticks_ms()
        while not self.stop_tracking:
            self.update_encoders()
            left_encoder = self.encoder1.get_cm_since_start()
            right_encoder = self.encoder2.get_cm_since_start()
            tmp = self.rot
            self.rot = (right_encoder-left_encoder)/(self.distance_between_encoders * math.pi) * 180 * self.encoder_turn_offset
            rot_rad = self.rot * math.pi / 180
            rot_change = (self.rot - tmp) * math.pi / 180
            left_encoder_change = left_encoder - left_encoder_prev
            right_encoder_change = right_encoder - right_encoder_prev
            encoder_avg = (right_encoder_change + left_encoder_change) / 2
            self.x += (left_encoder_change + right_encoder_change)/2 * math.cos(rot_rad + rot_change/2)
            self.y += (left_encoder_change + right_encoder_change)/2 * math.sin(rot_rad + rot_change/2)

            print(f"x: {round(self.x, 2)} cm\ny: {round(self.y, 2)} cm\nrot:{round(self.rot, 2)}")

            left_encoder_prev = left_encoder
            right_encoder_prev = right_encoder
            count+=1
        run_time = utime.ticks_diff(utime.ticks_ms(), start_time)
        self.stop_tracking = True
        print(f"ran at {count/run_time * 1000} Hz")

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
            m = self.target_acceleration
        else:
            m = acceleration
        speed = m * (b - (b ** 2 - (4 * a)/m) ** 0.5) / 2
        while b ** 2 - (4 * a)/m <= 0:
            m*=1.2
            speed = m * (b - (b ** 2 - (4 * a)/m) ** 0.5) / 2
        self.acceleration = m
        return speed

    def get_button(self):
        return self.button.value()

    def wait_for_button_press(self):
        while self.button.value() != 1:
            pass

    def move_cm(self, cm = 10, time_alotted = 1, direction = 1):
        self.global_speed = 10
        num_steps = cm * self.steps_per_cm * self.linear_offset_factor
        print("num_steps calculated")
        max_speed = self.calc_max_speed(time_alotted, num_steps)
        print("max_speed calcualted")
        distance_to_slow_down = 999999999
        distance_to_accelerate = 999999999
        loop_end_time = utime.ticks_us()
        print("pre for loop")
        # start_cm_1 = self.encoder1.get_cm_since_start()
        # start_cm_2 = self.encoder2.get_cm_since_start()
        cm_since_command_start_1 = 0
        cm_since_command_start_2 = 0
        if direction == 1:
            direction_sign = 1
        else:
            direction_sign = -1
        self.stepper1.set_dir(direction_sign)
        self.stepper2.set_dir(direction_sign)
        avg_cm = 0
        stepper_diff_pid = PID(1, 0.5, 0.5)
        while(cm_since_command_start_1 < cm and cm_since_command_start_2 < cm):
            if (self.use_encoders):
                avg_cm = (cm_since_command_start_1 + cm_since_command_start_2)/2
            else:
                avg_cm += self.global_speed / self.steps_per_cm * (1/self.control_loop_speed)
            if self.global_speed < max_speed and avg_cm < distance_to_accelerate:
                self.global_speed += self.acceleration * (1/(self.control_loop_speed))
                if self.global_speed >= max_speed:
                    distance_to_slow_down = cm - avg_cm
                    distance_to_accelerate = avg_cm
                    #print(distance_to_accelerate, distance_to_slow_down, num_steps)
            if self.global_speed > max_speed:
                self.global_speed = max_speed
            if avg_cm >= distance_to_slow_down:
                self.global_speed -= self.acceleration * (1/(self.control_loop_speed))
            if self.global_speed < 10:
                self.global_speed = 10 
            loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.control_loop_speed) * 1000000)) 
            cm_since_command_start_1 = self.encoder1.get_cm_since_start() - self.encoder1_last_command
            cm_since_command_start_2 = self.encoder2.get_cm_since_start() - self.encoder2_last_command
            encoders_diff = cm_since_command_start_2 - cm_since_command_start_1
            stepper_diff_pid.update_vals(encoders_diff)
            steppers_diff = stepper_diff_pid.get_value()
            if (encoders_diff > 1/self.steps_per_cm):
                steppers_diff = 0
                stepper_diff_pid.reset_controller()
            self.stepper1.set_speed(self.global_speed + steppers_diff / 2)
            self.stepper2.set_speed(self.global_speed - steppers_diff / 2)
            while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                pass
        self.stepper1.set_speed(0)
        self.stepper2.set_speed(0)
        if self.use_encoders:
            self.global_speed = self.adjustment_speed
            e1_done = False
            e2_done = False
            if direction == 1:
                self.encoder1_expected += num_steps / self.linear_offset_factor * self.encoder_linear_offset
                self.encoder2_expected += num_steps / self.linear_offset_factor * self.encoder_linear_offset
            else:
                self.encoder1_expected -= num_steps / self.linear_offset_factor * self.encoder_linear_offset
                self.encoder2_expected -= num_steps / self.linear_offset_factor * self.encoder_linear_offset
            deviation = max(abs(self.encoder1_expected - self.encoder1.get_cm_since_start() * self.steps_per_cm), abs(self.encoder2_expected - self.encoder2.get_cm_since_start() * self.steps_per_cm))
            
            while (not e2_done or not e1_done) and (not self.ignore_large_deviations or deviation < self.deviation_max):
                loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
                #print(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected)
                #print(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected)
                if not e1_done:
                    if self.encoder1.get_cm_since_start() * self.steps_per_cm > self.encoder1_expected:
                        self.stepper1.next_step(0)
                    elif self.encoder1.get_cm_since_start() * self.steps_per_cm < self.encoder1_expected:
                        self.stepper1.next_step(1)
                    if abs(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected) < 1:
                        e1_done = True
                        self.encoder1_last_command = self.encoder1.get_cm_since_start()
                    else:
                       e1_done = False
                if not e2_done:
                    if self.encoder2.get_cm_since_start() * self.steps_per_cm > self.encoder2_expected:
                        self.stepper2.next_step(0)
                    elif self.encoder2.get_cm_since_start() * self.steps_per_cm < self.encoder2_expected:
                        self.stepper2.next_step(1)
                    if abs(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected) < 1:
                        e2_done = True
                        self.encoder2_last_command = self.encoder2.get_cm_since_start()
                    else:
                        e2_done = False
                while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                    pass
            self.encoder1_last_command = self.encoder1.get_cm_since_start()
            if (self.ignore_large_deviations and deviation >= self.deviation_max):
                self.reset_encoders()
        
    def turn_right(self, degrees = 90, time_alotted = 1):
        steps_needed = degrees * self.steps_per_degree * self.rotation_offset_factor
        self.global_speed = 10
        max_speed = self.calc_max_speed(time_alotted, steps_needed, self.target_acceleration)
        distance_to_slow_down = 999999999
        distance_to_accelerate = 999999999
        loop_end_time = utime.ticks_us()
        for i in range(steps_needed):
            if self.global_speed < max_speed and i < distance_to_accelerate:
                self.global_speed += self.acceleration * (1/(self.global_speed))
                if self.global_speed >= max_speed:
                    distance_to_slow_down = steps_needed - i
                    distance_to_accelerate = i
            if self.global_speed > max_speed:
                self.global_speed = max_speed
            if i >=  distance_to_slow_down:
                self.global_speed -= self.acceleration * (1/(self.global_speed))
            if self.global_speed < 10:
                self.global_speed = 10
            loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
            self.stepper1.next_step()
            self.stepper2.next_step(0)
            while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                pass
        if self.use_encoders:
            self.global_speed = self.adjustment_speed
            e1_done = False
            e2_done = False
            self.encoder1_expected += steps_needed * self.encoder_arc_factor / self.rotation_offset_factor
            self.encoder2_expected -= steps_needed * self.encoder_arc_factor / self.rotation_offset_factor
            #print(f"encoder1 expected: {self.encoder1_expected}\nencoder2 expected: {self.encoder2_expected}")
            deviation = max(abs(self.encoder1_expected - self.encoder1.get_cm_since_start() * self.steps_per_cm), abs(self.encoder2_expected - self.encoder2.get_cm_since_start() * self.steps_per_cm))
            while (not e2_done or not e1_done) and (not self.ignore_large_deviations or deviation < self.deviation_max):
                loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
                #print(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected)
                ##print(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected)
                if not e1_done:
                    if self.encoder1.get_cm_since_start() * self.steps_per_cm > self.encoder1_expected:
                        self.stepper1.next_step(0)
                    elif self.encoder1.get_cm_since_start() * self.steps_per_cm < self.encoder1_expected:
                        self.stepper1.next_step(1)
                    if abs(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected) < 1:
                        e1_done = True
                        self.encoder1_last_command = self.encoder1.get_cm_since_start()
                    else:
                        e1_done = False
                if not e2_done:
                    if self.encoder2.get_cm_since_start() * self.steps_per_cm > self.encoder2_expected:
                        self.stepper2.next_step(0)
                    elif self.encoder2.get_cm_since_start() * self.steps_per_cm < self.encoder2_expected:
                        self.stepper2.next_step(1)
                    if abs(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected) < 1:
                        e2_done = True
                        self.encoder2_last_command = self.encoder2.get_cm_since_start()
                    else:
                        e2_done = False
                while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                    pass
    def move_grid(self, grids = 1, time_for_command = 1, direction = 1):
        self.move_cm(grids * self.grid_size, time_for_command, direction)
        #self.turn_right(grids * 1)

    def turn_left(self, degrees = 90, time_alotted = 1):
        steps_needed = degrees * self.steps_per_degree * self.rotation_offset_factor
        self.global_speed = 10
        max_speed = self.calc_max_speed(time_alotted, steps_needed, self.target_acceleration)
        distance_to_slow_down = 999999999
        distance_to_accelerate = 999999999
        loop_end_time = utime.ticks_us()
        for i in range(steps_needed):
            if self.global_speed < max_speed and i < distance_to_accelerate:
                self.global_speed += self.acceleration * (1/(self.global_speed))
                if self.global_speed >= max_speed:
                    distance_to_slow_down = steps_needed - i
                    distance_to_accelerate = i
            if self.global_speed > max_speed:
                self.global_speed = max_speed
            if i >=  distance_to_slow_down:
                self.global_speed -= self.acceleration * (1/(self.global_speed))
            if self.global_speed < 10:
                self.global_speed = 10
            loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
            self.stepper1.next_step(0)
            self.stepper2.next_step()
            while utime.ticks_diff(int(loop_end_time), utime.ticks_us()) > 0:
                pass
        if self.use_encoders:
            self.global_speed = self.adjustment_speed
            e1_done = False
            e2_done = False
            self.encoder1_expected -= steps_needed * self.encoder_arc_factor / self.rotation_offset_factor
            self.encoder2_expected += steps_needed * self.encoder_arc_factor / self.rotation_offset_factor
            deviation = max(abs(self.encoder1_expected - self.encoder1.get_cm_since_start() * self.steps_per_cm), abs(self.encoder2_expected - self.encoder2.get_cm_since_start() * self.steps_per_cm))
            while (not e2_done or not e1_done) and (not self.ignore_large_deviations or deviation < self.deviation_max):
                loop_end_time = utime.ticks_add(loop_end_time, int(1/(self.global_speed) * 1000000)) 
                if not e1_done:
                    if self.encoder1.get_cm_since_start() * self.steps_per_cm > self.encoder1_expected:
                        self.stepper1.next_step(0)
                    elif self.encoder1.get_cm_since_start() * self.steps_per_cm < self.encoder1_expected:
                        self.stepper1.next_step(1)
                    if abs(self.encoder1.get_cm_since_start() * self.steps_per_cm - self.encoder1_expected) < 1:
                        e1_done = True
                        self.encoder1_last_command = self.encoder1.get_cm_since_start()
                    else:
                        e1_done = False
                if not e2_done:
                    if self.encoder2.get_cm_since_start() * self.steps_per_cm > self.encoder2_expected:
                        self.stepper2.next_step(0)
                    elif self.encoder2.get_cm_since_start() * self.steps_per_cm < self.encoder2_expected:
                        self.stepper2.next_step(1)
                    if abs(abs(self.encoder2.get_cm_since_start() * self.steps_per_cm - self.encoder2_expected)) < 1:
                        e2_done = True
                        self.encoder2_last_command = self.encoder2.get_cm_since_start()
                    else:
                        e2_done = False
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
        command_times = []
        time_decrease = 0
        for i in commands:
            steps = self.process_command(i)
            steps_total += steps
        average_speed = steps_total/target_time
        for i in commands:
            steps = self.process_command(i)
            min_time = self.calc_min_time(steps, self.acceleration)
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
        steps_total, command_distances= self.process_commands(commands, target_time)
        self.average_speed = steps_total/target_time
        end_time = utime.ticks_add(utime.ticks_ms(), int(target_time * 1000))
        self.reset_encoders()
        time_left = utime.ticks_diff(end_time, utime.ticks_ms())
        _thread.start_new_thread(self.track_encoders, ())
        time_sums = 0
        #print(command_times)
        #print(sum(command_times))
        time_change = 0
        commands_left = len(commands)
        self.stepper1.stepper_on(1)
        self.stepper2.stepper_on(1)
        start_time = utime.ticks_ms()
        for i in range(len(commands)):
            command = commands[i]
            time_for_command = command_distances[i] / self.average_speed
            #time_change = (sum(command_times[i:])*1000 - time_left)/commands_left/1000

            self.execute_command(command, time_for_command)
            steps_total -= self.process_command(command)
            utime.sleep_ms(self.command_delay)
            time_left = utime.ticks_diff(end_time, utime.ticks_ms())
            self.average_speed = steps_total / time_left * 1000
            if time_left < 0:
                self.average_speed = self.max_speed
            time_sums += time_for_command
            commands_left -= 1
            print(f"time left: {time_left/1000}\ntime_for_command: {time_for_command}\ntime_sum: {time_sums}")
            with open("log.txt", "a") as log:
                log.write(str(time_for_command))
        self.stepper1.set_speed(0)
        self.stepper2.set_speed(0)
        print(f"time elapsed: {utime.ticks_diff(utime.ticks_ms(), start_time)}")
        self.stop_tracking = True
        
    
