"""
quadrature_encoder.py
=====================
Hardware quadrature encoder for RP2040 via PIO (MicroPython).

Converted from the official Raspberry Pi PIO assembly
(c) 2023 Raspberry Pi (Trading) Ltd.  BSD-3-Clause.

Runs the state machine at the maximum SM clock (sysclk),
sustaining up to sysclk / 10 step transitions per second
(12.5 Msteps/s at 125 MHz).

Requires: MicroPython with rp2 module (RP2040 / Pico).
"""

import rp2
from machine import Pin
from rp2 import PIO

# ═══════════════════════════════════════════════════════════════
#  CONFIGURATION  –  inject these or edit before calling start()
# ═══════════════════════════════════════════════════════════════

PIN_A         = 10       # GPIO – quadrature channel A
PIN_B         = 11      # GPIO – quadrature channel B   (MUST equal PIN_A + 1)
PIO_NUM       = 0       # PIO peripheral: 0 or 1
SM_ID         = 0       # State-machine ID within the chosen PIO: 0-3
SM_FREQ       = 0       # SM clock in Hz.  0 = maximum (sysclk, 125 / 133 MHz)
INITIAL_COUNT = 0       # Starting count (32-bit signed)
PULL_MODE     = 0       # 0 = floating, 1 = pull-up, 2 = pull-down

# ═══════════════════════════════════════════════════════════════
#  PIO PROGRAM  (24 instructions, 0-23)
#
#  4-bit state index  =  [old_A, old_B, new_A, new_B]
#
#             new=00        new=01        new=10        new=11
#  old  ┌─────────────┬──────────────┬─────────────┬─────────────┐
#   00  │  no-change  │  decrement   │  increment  │  no-change  │
#   01  │  increment  │  no-change   │  no-change  │ decrement   │
#   10  │  decrement  │  no-change   │  no-change  │ increment   │
#   11  │  no-change  │  increment   │  decrement  │  no-change  │
#       └─────────────┴──────────────┴─────────────┴─────────────┘
# ═══════════════════════════════════════════════════════════════

@rp2.asm_pio(in_shiftdir=PIO.SHIFT_LEFT, out_shiftdir=PIO.SHIFT_LEFT)
def quadrature_encoder():
    # ── 16-entry computed-jump table ──────────────────────────
    jmp("update")                  #  0
    jmp("decrement")              #  1
    jmp("increment")              #  2
    jmp("update")                 #  3
    jmp("increment")              #  4
    jmp("update")                 #  5
    jmp("update")                 #  6
    jmp("decrement")              #  7
    jmp("decrement")              #  8
    jmp("update")                 #  9
    jmp("update")                 # 10
    jmp("increment")              # 11
    jmp("update")                 # 12
    jmp("increment")              # 13
    label("decrement")
    jmp(y_dec, "update")          # 14  Y = Y − 1
    label("update")
    wrap_target()
    mov(isr, y)                  # 15  ISR ← Y
    push(noblock)                # 16  RX FIFO ← ISR  (non-blocking)
    label("sample_pins")
    out(isr, 2)                  # 17  ISR ← OSR[1:0]        (old state)
    in_(pins, 2)                 # 18  ISR ← …| pins[1:0]    (new state)
    mov(osr, isr)                # 19  OSR ← ISR              (save for next cycle)
    mov(pc, isr)                 # 20  PC  ← ISR              (computed jump)
    label("increment")
    mov(y, invert(y))            # 21  Y = ~Y  = −(Y+1)
    jmp(y_dec, "increment_cont") # 22  Y = Y−1 = −(Y+2)
    label("increment_cont")
    mov(y, invert(y))            # 23  Y = ~Y  = +1 net
    wrap()                        #     → wraps to "update" (addr 15)


# ═══════════════════════════════════════════════════════════════
#  SETUP / TEARDOWN
# ═══════════════════════════════════════════════════════════════

def _validate():
    assert PIN_B == PIN_A + 1, (
        f"PIO requires contiguous input pins: got A={PIN_A}, B={PIN_B}"
    )
    assert PIO_NUM in (0, 1), f"PIO_NUM must be 0 or 1, got {PIO_NUM}"
    assert 0 <= SM_ID <= 3,    f"SM_ID must be 0-3, got {SM_ID}"


def _make_sm():
    _validate()

    # Configure the two quadrature input pins
    pa = Pin(PIN_A, Pin.IN)
    pb = Pin(PIN_B, Pin.IN)
    if PULL_MODE == 1:
        pa.pull(Pin.PULL_UP)
        pb.pull(Pin.PULL_UP)
    elif PULL_MODE == 2:
        pa.pull(Pin.PULL_DOWN)
        pb.pull(Pin.PULL_DOWN)

    sm = rp2.StateMachine(
        SM_ID,
        quadrature_encoder,
        freq=SM_FREQ,
        in_base=Pin(PIN_A),
    )
    return sm


# ═══════════════════════════════════════════════════════════════
#  PUBLIC API
# ═══════════════════════════════════════════════════════════════

def start():
    """
    Configure pins, create the state machine, and start it.
    Returns the StateMachine handle (needed for all subsequent calls).
    """
    sm = _make_sm()
    sm.active(1)
    return sm


def stop(sm):
    """Halt the state machine."""
    sm.active(0)


def read(sm):
    """
    Return the current signed-32-bit encoder count.

    Protocol (from the original PIO comment):
      1. Drain every pending word in the RX FIFO.
      2. Wait one sample period (≈ 4-10 SM cycles) for a fresh push.
      3. Return the last value seen.
    """
    import time

    last = INITIAL_COUNT
    # ── drain ──
    while True:
        v = sm.rx()
        if v < 0:          # FIFO empty
            break
        last = v
    # ── wait for one fresh sample (1 µs ≫ 10 SM cycles @ 125 MHz) ──
    time.sleep_us(1)
    v = sm.rx()
    if v >= 0:
        last = v
    # ── interpret as signed 32-bit ──
    if last >= 0x8000_0000:
        last -= 0x1_0000_0000
    return last