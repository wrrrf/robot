import stepper_driver, robot_basic
from machine import Pin
import utime
from file_to_lines import file_to_lines

led = Pin(25, Pin.OUT)
led.high()
def main():
    stepper1=stepper_driver.Stepper_2_Pin(0, 1)
    stepper2=stepper_driver.Stepper_2_Pin(2, 3)
    r = robot_basic.Robot(stepper1, stepper2, microsteps = 8)
    r.wait_for_button_press()
    print("starting!")
    commands = file_to_lines(commands.txt)
    r.execute_commands(commands, 30)
if __name__ == "__main__":
    main()