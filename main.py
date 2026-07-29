import stepper_driver, ev, encoder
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
    vehicle = vehicle.Vehicle(stepper1, stepper2, encoder1, encoder2, microsteps = 8)
    print("waiting for button press . . .")
    vehicle.wait_for_button_press()
    print("starting!")
    utime.sleep_ms(3000)
    try:
        vehicle.encoder1.set_zero()
        vehicle.encoder2.set_zero()
        vehicle.start_tracking()
        while True:
            print(f"position: {vehicle.x}, {vehicle.y}\nangle: {vehicle.angle}\n")
            utime.sleep_ms(250)
    except KeyboardInterrupt:
        vehicle.stop_tracking()

if __name__ == "__main__":
    main()