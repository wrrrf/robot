from machine import Pin
from time import sleep
import rp2
import utime

@rp2.asm_pio(set_init=(rp2.PIO.OUT_LOW,))
def stepper_manager():
    label("loop_start")
    pull(noblock)
    mov(x, osr)
    jmp(not_x, "wait")
    mov(y, x)
    set(pins, 1)[31]
    nop()
    set(pins, 0)
    label("delay")
    jmp(x_dec, "delay")
    mov(x, y)
    jmp("loop_start")

    label("wait")
    pull(noblock)
    mov(x, osr)
    jmp(not_x, "wait")
    mov(y, x)
    jmp("loop_start")

class Stepper_2_Pin:
    def __init__(self, step_pin, dir_pin, pio_ID = 0, steps_per_cm = 20):
        self.current_step = 0
        self.dir = 1
        self.dir_pin = Pin(dir_pin, Pin.OUT, value=0)
        self.step_pin = Pin(step_pin, Pin.OUT, value=0)
        self.dir_pin.init(Pin.OUT, pull=None) 
        self.step_pin.init(Pin.OUT, pull=None)
        self.dir_pin.value(self.dir)
        self.sm = rp2.StateMachine(pio_ID, stepper_manager, freq = 1000000, set_base=self.step_pin, out_base=self.step_pin)
        self.steps_per_cm = steps_per_cm
        self.max_delay = 100000

    @staticmethod
    def set_pin(pin, val):
        if val == 1:
            pin.high()
        else:
            pin.low()

    @staticmethod
    def pulse_pin(pin, delay = 2):
        pin.high()
        utime.sleep_us(delay)
        pin.low()

    # @rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
    # def stepper_manager():
    #     pull(block)
    #     set(pins, 1)[31]
    #     set(pins, 0)

    def stepper_on(self, state):
        self.sm.active(state)

    def set_speed(self, speed): #in cm/s
        speed = speed * self.steps_per_cm
        if(speed >= 0):
            self.set_dir(1)
        else:
            self.set_dir(0)
        if speed == 0:
            self.sm.put(0)
        else:
            delay = int(1000000/speed)
            if (delay > self.max_delay):
                delay = self.max_delay
            if self.sm.tx_fifo() < 1:
                self.sm.put(delay - 31)

    def set_dir(self, direction):
        if direction == 1:
            self.dir_pin.value(1)
        else:
            self.dir_pin.value(0)

    def next_step(self, direction = 1):
        self.dir_pin.value(direction)
        Stepper_2_Pin.pulse_pin(self.step_pin)
    
    def disable(self):
        pass

class Stepper_4_Pin():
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