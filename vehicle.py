import time
import utime
import math
import _thread
import rp2
from machine import Pin
from encoder import Encoder
from pid import Pid_Controller as PID
from stanley_controller import Stanley_Controller as Stanley
import machine
import random

YES_STRINGS = ["on", "yes", "true"]
NO_STRINGS = ["off", "no", "false"]
config_name = "ev.conf"

def get_magnitude(x, y):
    return math.sqrt(x ** 2 + y ** 2)

class Vehicle:
    def __init__(self, motor1, motor2, encoder1, encoder2, button_pin = 22, microsteps = 8, use_encoders = True):

        self.microsteps = microsteps
        self.motor1 = motor1
        self.motor2 = motor2
        self.encoder1 = encoder1
        self.encoder2 = encoder2

        self.distance_between_wheels = 19.085404
        self.distance_between_encoders = 21.85
        self.wheel_diameter = 7.3025

        self.radians_per_cm = 2 * math.pi/(self.wheel_diameter * math.pi)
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

        self.nums = []  

        self.button_press_time = 0

        self.sight_adjustment = (18.3, 709) #crosstrack error, distance
        self.sight_adjustment_angle = 0.0187478031977 # -arctan(crosstrack, distance) (negative crosstrack is left)
        self.sight_adjustment_encoder_diff = -(self.distance_between_encoders * self.sight_adjustment_angle)/2

    def wait_for_button_press(self):
        try:
            button_pressed = False
            while not button_pressed:
                if self.button.value() == 1:
                    button_pressed = True
                    self.button_press_time = utime.ticks_us()
            return 0
        except KeyboardInterrupt:
            return -1

    def start_tracking(self):
        self.x = 0
        self.y = 0
        self.encoder1.set_zero()
        self.encoder2.set_zero()
        _thread.start_new_thread(self.__track_position, ())

    def stop_tracking(self):
        self.tracking = False

    @micropython.native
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

            self.encoder2.update_pos()
            self.encoder1.update_pos()
            e1 = self.encoder1.get_cm_since_start()
            e2 = self.encoder2.get_cm_since_start()
            e1_distance_since_last_measurement = e1-e1_counter
            e2_distance_since_last_measurement = e2-e2_counter
            e1_counter = e1
            e2_counter = e2

            angle_new = ((e1 + self.sight_adjustment_encoder_diff)-(e2 - self.sight_adjustment_encoder_diff))/ self.distance_between_encoders * float(1)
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
            ang = -angle_new % (2 * math.pi)
            if (ang > math.pi):
                self.angle = -(math.pi - ang % (math.pi))
            else:
                self.angle = ang
            # self.angle += self.sight_adjustment_angle

    def set_speed(self, speed): #in cm/s
        # print(f"speed: {speed}")
        speed = speed * self.radians_per_cm
        turn_diff = self.distance_between_wheels * self.target_turn_rate/2 * self.radians_per_cm
        self.motor1.set_speed(speed - turn_diff)
        self.motor2.set_speed(speed + turn_diff)
        self.target_speed = speed

    # def set_speed(self, speed): #in cm/s
    #     print(f"speed: {speed}")
    #     self.motor1.set_speed(speed)
    #     self.motor2.set_speed(speed)
    #     self.target_speed = speed

    def set_turn(self, turn_rate):
        self.target_turn_rate = turn_rate
        turn_diff = self.distance_between_wheels * self.target_turn_rate/2 * self.radians_per_cm
        self.motor1.set_speed(self.target_speed - turn_diff)
        # print(f"turn_diff_motor_1: {self.distance_between_wheels/2 * self.target_turn_rate/2}")
        self.motor2.set_speed(self.target_speed + turn_diff)

    def set_target(self, x, y):
        self.target_x = x
        self.target_y = y

    def get_desired_distance(self, time, distance, o_factor, max_time, direction = 1):
        if time > max_time:
            time = max_time
        return (-(1/3) * o_factor * time ** 3 + (1/2) * o_factor * max_time * time ** 2) * direction

    # def get_crosstrack_error(self, x1, y1, x2, y2, posx, posy, distance_since_start):
    #     if (abs(x1 - x2) < 5 ):
    #         # print(f"crosstrack: {x1 - posx}")
    #         return x1 - posx
    #     slope = (y1 - y2)/(x1 - x2)
    #     error = (slope*posx - posy + (-slope * x1 + y1))/math.sqrt(slope ** 2 + 1)
    #     # print(f"crosstrack: {error}")
    #     return error

    def get_crosstrack_error(self, x1, y1, x2, y2, posx, posy, distance_since_start):
        dx = x2 - x1
        dy = y2 - y1
        
        rx = posx - x1
        ry = posy - y1
        
        # Calculate path length using math.sqrt instead of math.hypot
        path_length = math.sqrt(dx**2 + dy**2)
        
        if path_length == 0:
            return math.sqrt(rx**2 + ry**2)
            
        # 2D Cross Product / Path Length
        return (dx * ry - dy * rx) / path_length

    def get_heading_error(self, target_heading):
        # print(f"x1, y1, x2, y2: {x1, y1, x2, y2}")
        # print(f"desired_angle: {desired_angle}")
        return -(target_heading - self.angle)

    def run_to_target(self, time, run_allowance = 0):


        start_time = utime.ticks_us()
        end_time = utime.ticks_add(start_time, int(time * 1000000.0))
        current_time = utime.ticks_us()


        target_vector = (self.target_x - self.x, self.target_y - self.y)
        normal_vector = (math.cos(self.angle + math.pi/2), math.sin(self.angle + math.pi/2))
        if (get_magnitude(target_vector[0], target_vector[1])) == 0:
            while (utime.ticks_diff(utime.ticks_add(end_time, int(run_allowance * 1000000)), current_time) >= 0):
                self.motor1.brake()
                self.motor2.brake()
                current_time = utime.ticks_us()
        else:
            angle_diff = (target_vector[0] * normal_vector[0] + target_vector[1] * normal_vector[1])/(get_magnitude(target_vector[0], target_vector[1]) * get_magnitude(normal_vector[0], normal_vector[1]))
            angle_diff = math.acos(angle_diff)
            # print(angle_diff)
            if (angle_diff < math.pi/2):
                direction = 1
            else:
                direction = -1
            # print(direction)

            pid_controller = PID(4, 0.01, 0.006, 300, -300);
            stanley_controller = Stanley(0.75)
            # stanley_controller = Stanley(0)
            heading_pid_controller = PID(2, 0.002, 0.0, math.pi, -math.pi)
            distance = math.sqrt((self.target_x - self.x) ** 2 + (self.target_y - self.y) ** 2)
            o_factor = 6 * distance / time ** 3
            start_x = self.x
            start_y = self.y
            distance_since_start = math.sqrt( (self.x - start_x) ** 2 + (self.y - start_y) ** 2 )
            max_speed = -1
            count = 0
            target_heading_stanley = math.atan2((-start_y + self.target_y), (-start_x + self.target_x)) - math.pi / 2
            if (direction == -1):
                target_heading_stanley = (target_heading_stanley - math.pi) % (2*math.pi)
            while (utime.ticks_diff(utime.ticks_add(end_time, int(run_allowance * 1000000)), current_time) >= 0):
                target_distance = self.get_desired_distance((current_time-start_time) / 1000000, distance, o_factor, time, direction)
                error = target_distance - distance_since_start
                pid_controller.update_vals(error)
                speed = pid_controller.get_value()
                heading_error = self.get_heading_error(target_heading_stanley)
                crosstrack_error = self.get_crosstrack_error(start_x, start_y, self.target_x, self.target_y, self.x, self.y, distance_since_start)
                # target_heading = stanley_controller.get_value(-heading_error, -crosstrack_error * direction, self.target_speed)
                target_heading = stanley_controller.get_value(-heading_error, -crosstrack_error, self.target_speed)
                heading_error_pid = target_heading - self.angle
                heading_pid_controller.update_vals(heading_error_pid)
                turn = heading_pid_controller.get_value()
                self.set_speed(speed)
                self.set_turn(turn)
                self.motor1.update()
                self.motor2.update()
                etime = utime.ticks_diff(utime.ticks_us(), self.button_press_time)/1000000
                distance_since_start = direction * math.sqrt( (self.x - start_x) ** 2 + (self.y - start_y) ** 2 )
                current_time = utime.ticks_us()
                # utime.sleep_ms(10)
                count += 1
                self.nums.append({
                    "time": etime,
                    # "error": error,
                    # "distance_since_start": distance_since_start, 
                    # "target_distance": target_distance,
                    # "x": self.x,
                    # "y": self.y,
                    "angle": self.angle,
                    "crosstrack_error": crosstrack_error,
                    "heading_error_stanley": heading_error,
                    "heading_error": target_heading - self.angle,
                    "target_heading": target_heading,
                    "steering_strength": turn,
                    "target_heading_stanley": target_heading_stanley,
                    "direction": direction
                    # "motor1_target_speed": self.motor1.target_speed,
                    # "motor2_target_speed": self.motor2.target_speed,
                    # "motor1_speed": self.motor1.speed,
                    # "motor2_speed": self.motor2.speed,
                    # "motor1_raw": self.motor1.raw_speed,
                    # "motor2_raw": self.motor2.raw_speed,
                    # "motor1_count": self.motor1.current_pos,
                    # "motor2_count": self.motor2.current_pos,
                    # "motor1_duty": self.motor1.duty,
                    # "motor2_duty": self.motor2.duty,
                    # "distance_p": pid_controller.p,
                    # "distance_i": pid_controller.i,
                    # "distance_d": pid_controller.d
                    })
            
            print(f"ended at: {self.x, self.y}\nafter {count} loops")
            self.set_speed(0)
            self.set_turn(0)
            self.motor1.brake()
            self.motor2.brake()

    def start_run(self):
        self.start_tracking()

    def exit(self):
        self.stop_tracking()
        self.set_speed(0)
        self.set_turn(0)
        utime.sleep_ms(1000)
        self.motor1.stop()
        self.motor2.stop()
        with open(f"log.txt", "w") as f:
            for val in self.nums:
                for key in val:
                    f.write(f"{key}:{val[key]}, ")
                f.write("\n")
            f.write(f"#ended at x: {self.x} y: {self.y}")
        
            

