import stepper_driver, vehicle, encoder
from machine import Pin
from file_to_lines import file_to_lines
import machine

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
    ev = vehicle.Vehicle(stepper1, stepper2, encoder1, encoder2, microsteps = 8)
    print("waiting for button press . . .")
    button_status=ev.wait_for_button_press()
    if(button_status == 0):
        print("starting!")
        ev.start_tracking()
        ev.set_target(0, 200)
        ev.run_to_target(3)
        ev.exit()
    # machine.reset()

if __name__ == "__main__":
    main()