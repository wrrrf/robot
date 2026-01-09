from stepper_driver import Stepper_2_Pin
import utime
stepper = Stepper_2_Pin(0, 1)
for i in range(1600):
    stepper.next_step(0)
    utime.sleep_ms(5)