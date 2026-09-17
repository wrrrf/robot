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
        ev.start_tracking()
        ev.set_target(0, -120)
        ev.run_to_target(1.5)
        ev.exit()
        # ev.motor1.motor_b.duty_u16(65535)
        # ev.motor2.motor_b.duty_u16(65535)
        # start_time = utime.ticks_ms()
        # while(utime.ticks_diff(utime.ticks_ms(), start_time) < 1000):
        #     pass
        # ev.motor1.stop()
        # ev.motor2.stop()
    #     # ev.motor1.motor_b.duty_u16(65535)
    #     # ev.motor2.motor_b.duty_u16(65535)
    #     # start_time = utime.ticks_ms()
    #     # while(utime.ticks_diff(utime.ticks_ms(), start_time) < 500):
    #     #     pass
    #     # ev.motor1.stop()
    #     # ev.motor2.stop()
    # # machine.reset()

if __name__ == "__main__":
    main()