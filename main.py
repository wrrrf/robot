import stepper_driver, robot_basic
from machine import Pin
import imu_mag
import utime

led = Pin(25, Pin.OUT)
def main():
    stepper1 = stepper_driver.Stepper_2_Pin(0, 1)
    stepper2 = stepper_driver.Stepper_2_Pin(2, 3)
    r = robot_basic.Robot(stepper1, stepper2)
    r.wait_for_button_press()
    print("starting!")
    commands = [
        "m",
        "l",
        "m"
    ]
    r.execute_commands(commands, 12)
    # led.high()
    # imu_mag.m.ak8963.calibrate(50)
    # led.low()
    # while True:
    #     r.wait_for_button_press()
    #     r.execute_commands(commands, 14)
    #     r.disable_steppers()

if __name__ == "__main__":
    main()