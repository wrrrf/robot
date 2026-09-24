import vehicle, encoder

from machine import Pin

from file_to_lines import file_to_lines

import machine

import motor_driver

import utime



led = Pin(25, Pin.OUT)

led.high()

def main():

    motor1 = motor_driver.encoder_motor(10, 11, 0, 1, reverse=False, sm_id=0)

    motor2 = motor_driver.encoder_motor(12, 13, 2, 3, reverse=True, sm_id=1)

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

    ev.start_run()

    if(button_status == 0):

        print("starting!")

        ev.set_target(0, 400)

        ev.run_to_target(3.48915, 0)

        ev.set_target(0, 800)

        ev.run_to_target(3.48915, 0)

        ev.set_target(0, 500)

        ev.run_to_target(3.02169, 0.25)

        # ev.set_target(0, 600)

        # ev.run_to_target(3.6, 0.0)
        
        # ev.set_target(0, 1200)

        # ev.run_to_target(6.6667, 0.25)

        # ev.set_target(0, 800)

        # ev.run_to_target(6, 0.25)

        ev.exit()



if __name__ == "__main__":

    main()
