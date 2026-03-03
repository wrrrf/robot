from stepper_driver import Stepper_2_Pin
import utime
stepper = Stepper_2_Pin(0, 1)
stepper.set_dir(1)
stepper.set_speed(0)

speed = input("enter a new speed: ")
stepper.set_speed(int(speed))
print("speed set too:", speed, "steps per second")
while speed != "q":
    speed = (input("enter a new speed: "))
    stepper.set_speed(int(speed))