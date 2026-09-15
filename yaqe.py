# SPDX-FileCopyrightText: 2022 Jamon Terrell <github@jamonterrell.com>
# SPDX-License-Identifier: MIT

from rp2 import PIO, StateMachine, asm_pio
import rp2
from machine import Pin
import utime

@asm_pio(autopush=True, push_thresh=32)
def encoder():
    label("start")
    wait(0, pin, 0)         # Wait for CLK to go low
    jmp(pin, "WAIT_HIGH")   
    
    mov(x, invert(x))       # Increment X
    jmp(x_dec, "nop1")
    label("nop1")
    mov(x, invert(x))
    jmp("edge2")            # FIX: Jump over the decrement
    
    label("WAIT_HIGH")      
    jmp(x_dec, "nop2")      # Decrement X
    label("nop2")
    
    label("edge2")
    wait(1, pin, 0)         # Wait for CLK to go high
    jmp(pin, "WAIT_LOW")    
    
    jmp(x_dec, "nop3")      # Decrement X
    label("nop3")
    jmp("start")            # FIX: Jump over the increment
    
    label("WAIT_LOW")       
    mov(x, invert(x))       # Increment X
    jmp(x_dec, "nop4")
    label("nop4")
    mov(x, invert(x))
    wrap()

class QuadratureEncoder:
    def __init__(self, sm_id, in_base):
        block = 0
        if (sm_id > 4):
            block = 1
        rp2.PIO(block).remove_program()
        rp2.PIO(block).add_program(encoder)
        self.sm = StateMachine(sm_id, encoder, freq=125_000_000, in_base=Pin(in_base, Pin.IN, Pin.PULL_DOWN), jmp_pin=Pin(in_base + 1, Pin.IN, Pin.PULL_DOWN))
        self.sm.active(1)
        self.sm.exec("in_(x, 32)")
        self.start = self.sm.get()
        if self.start & 0x80000000:
            self.start -= 0x100000000

    def get_count(self):
        self.sm.exec("in_(x, 32)")
        val = self.sm.get()
        if val & 0x80000000:
            val -= 0x100000000
            
        return self.start - val
    