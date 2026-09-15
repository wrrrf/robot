import rp2
from machine import Pin
import machine

@rp2.asm_pio(
    in_shiftdir=rp2.PIO.SHIFT_LEFT, 
    out_shiftdir=rp2.PIO.SHIFT_RIGHT,
    autopush=True,
    push_thresh=32
)
def quadrature_encoder():
    # 16-entry jump table for all possible 4-bit state transitions (0 to 15)
    jmp("process")  # 0
    jmp("dec_y")    # 1
    jmp("inc_y")    # 2
    jmp("process")  # 3
    jmp("inc_y")    # 4
    jmp("process")  # 5
    jmp("process")  # 6
    jmp("dec_y")    # 7
    jmp("dec_y")    # 8
    jmp("process")  # 9
    jmp("process")  # 10
    jmp("inc_y")    # 11
    jmp("process")  # 12
    jmp("inc_y")    # 13
    jmp("process")  # 14
    jmp("process")  # 15

    # Decrement handler
    label("dec_y")
    jmp(y_dec, "process")

    # Increment handler
    label("inc_y")
    mov(y, invert(y))
    jmp(y_dec, "skip")
    label("skip")
    mov(y, invert(y))

    # Main polling and dispatch loop
    wrap_target()
    label("process")
    mov(isr, null)                        # Clear ISR
    out(isr, 2)                           # Shift old state from OSR
    in_(pins, 2)                          # Shift new state from pins
    mov(osr, isr)                         # Save current state for next cycle
    mov(pc, isr)                          # Computed jump to table index
    wrap()


class QuadratureEncoder:
    def __init__(self, sm_id, pin_base, max_step_rate=0):
        pin_a = Pin(pin_base, Pin.IN, Pin.PULL_UP)
        pin_b = Pin(pin_base + 1, Pin.IN, Pin.PULL_UP)

        freq = machine.freq() if max_step_rate == 0 else (10 * max_step_rate)

        # Let MicroPython handle the program loading and offset allocation automatically
        self.sm = rp2.StateMachine(
            sm_id, 
            quadrature_encoder, 
            freq=freq, 
            in_base=pin_a,
            jmp_pin=pin_a
        )

        self.sm.exec("mov(y, null)")
        self.sm.active(1)

    def get_count(self):
        while self.sm.rx_fifo():
            self.sm.get()
            
        self.sm.exec("in_(y, 32)")
        ret = self.sm.get()
            
        if ret & 0x80000000:
            ret -= 0x100000000
            
        return ret