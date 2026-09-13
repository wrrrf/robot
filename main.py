import vehicle, encoder
from machine import Pin
from file_to_lines import file_to_lines
import machine
import motor_driver

led = Pin(25, Pin.OUT)
led.high()
def main():
    motor1 = motor_driver.encoder_motor(10, 11, 0, 1, reverse=True)
    motor2 = motor_driver.encoder_motor(13, 12, 2, 3, reverse=False)
    try:
        encoder1=encoder.Encoder(6, 7, 4, i2c_id=1, direction=-1)
        encoder2=encoder.Encoder(8, 9, 5)
    except IndexError:
        encoder1 = encoder.Encoder(6, 7, 4, i2c_id=1, direction=-1, fake = True)
        encoder2 = encoder.Encoder(8, 9, 5, fake = True)
        print("WARNING, ENCODERS FAILED TO INITIALIZE")
    ev = vehicle.Vehicle(motor1, motor2, encoder1, encoder2)
    print("waiting for button press . . .")
    button_status=ev.wait_for_button_press()
    if(button_status == 0):
        print("starting!")
        ev.start_tracking()
        ev.set_target(0, 300)
        ev.run_to_target(3.33333)
        ev.exit()
    # machine.reset()

if __name__ == "__main__":
    main()