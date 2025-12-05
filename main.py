import robot, stepper_driver

def main():
    stepper1 = stepper_driver.Stepper(0, 1, 2, 3)
    stepper2 = stepper_driver.Stepper(4, 5, 6, 7)
    r = robot.Robot(stepper1, stepper2)
    commands = [
        "m 10 cm"
    ]
    r.execute_commands(commands, 7)
    # r.test_run()
    r.disable_steppers()

if __name__ == "__main__":
    main()