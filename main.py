import stepper_driver, vehicle, encoder
from machine import Pin
import utime
from file_to_lines import file_to_lines

led = Pin(25, Pin.OUT)
led.high()
def main():
    stepper2=stepper_driver.Stepper_2_Pin(2, 3, 0)
    stepper1=stepper_driver.Stepper_2_Pin(0, 1, 1)
    stepper1.stepper_on(1)
    stepper2.stepper_on(1)
    try:
        encoder1=encoder.Encoder(6, 7, 4, i2c_id=1, direction=-1)
        encoder2=encoder.Encoder(8, 9, 5)
    except IndexError:
        encoder1 = encoder.Encoder(6, 7, 4, i2c_id=1, direction=-1, fake = True)
        encoder2 = encoder.Encoder(8, 9, 5, fake = True)
        print("WARNING, ENCODERS FAILED TO INITIALIZE")
    ev = vehicle.Vehicle(stepper1, stepper2, encoder1, encoder2, microsteps = 8)
    print("waiting for button press . . .")
    ev.wait_for_button_press()
    print("starting!")
    ev.start_tracking()
    ev.set_target(20, 0)
    ev.run_to_target(1)

if __name__ == "__main__":
    main()