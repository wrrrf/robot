import stepper_driver, robot_main, encoder
from machine import Pin
import utime
from file_to_lines import file_to_lines

led = Pin(25, Pin.OUT)
led.high()
def main():
    stepper2=stepper_driver.Stepper_2_Pin(2, 3, 0)
    stepper1=stepper_driver.Stepper_2_Pin(0, 1, 1)
    try:
        encoder1=encoder.Encoder(6, 7, 4, i2c_id=1, direction=-1)
        encoder2=encoder.Encoder(8, 9, 5)
    except IndexError:
        encoder1 = encoder.Encoder(6, 7, 4, i2c_id=1, direction=-1, fake = True)
        encoder2 = encoder.Encoder(8, 9, 5, fake = True)
        print("WARNING, ENCODERS FAILED TO INITIALIZE")
    r = robot_main.Robot(stepper1, stepper2, encoder1, encoder2, microsteps = 8)
    print("waiting for button press . . .")
    r.wait_for_button_press()
    print("starting!")
    utime.sleep_ms(3000)
    commands_raw = file_to_lines("commands.txt")
    time_raw = commands_raw[0]
    if (time_raw.split(" ")[0].lower() == "time"):
        time = float(time_raw.split(" ")[1])
    else:
        time = float(time_raw.split(" ")[0])
    commands = commands_raw[1:]
    r.execute_commands(commands, time)
if __name__ == "__main__":
    main()