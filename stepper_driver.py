from machine import Pin
from time import sleep

class Stepper():

    step_sequence = [
        [1, 0, 1, 0],
        [0, 1, 1, 0],
        [0, 1, 0, 1],
        [1, 0, 0, 1],
    ]

    current_step = 0

    def __init__(self, pin1, pin2, pin3, pin4):
        self.pin1 = Pin(pin1, Pin.OUT)
        self.pin2 = Pin(pin2, Pin.OUT)
        self.pin3 = Pin(pin3, Pin.OUT)
        self.pin4 = Pin(pin4, Pin.OUT)
        self.pins = [self.pin1, self.pin2, self.pin3, self.pin4]

    @staticmethod
    def set_pin(pin, val):
        if val == 1:
            pin.high()
        else:
            pin.low()

    def set_coils(self, sequence):
        for i in range(len(sequence)):
            Stepper.set_pin(self.pins[i], sequence[i])

    def set_step(self, step):
        self.set_coils(self.step_sequence[step % 4])

    def next_step(self, direction = 1):
        self.current_step += direction
        self.set_step(self.current_step)
        # print("taking a step!")

    # def run(self):
    #     if self.target_step > self.current_step:
    #         self.next_step()
    #     elif self.target_step < self.current_step:
    #         self.next_step(-1)

    # def move(steps):
    #     self.target_step = self.current_step + steps

    def disable(self):
        self.set_coils([0, 0, 0, 0])