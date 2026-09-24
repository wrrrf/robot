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

    if(button_status == 0):

        print("starting!")

        ev.start_run()

        ev.set_target(0, 1200)

        ev.run_to_target(6.667, 0.25)

        # ev.set_target(0, 0)

        # ev.run_to_target(4.1, 0.25)

        # ev.set_target(0, 0)

        # ev.run_to_target(3.33, 0.25)

        ev.exit()

        # ev.set_speed(100)

        # ev.set_turn(1)

        # ev.motor1.update()

        # ev.motor2.update()

        # for i in range(100):

        #     ev.motor1.update()

        #     ev.motor2.update()

        #     utime.sleep_ms(20)

        # ev.motor1.stop()

        # ev.motor2.stop()

        # ev.exit()

    # machine.reset()



if __name__ == "__main__":

    main()
