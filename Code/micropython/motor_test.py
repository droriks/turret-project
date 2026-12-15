# motor_test.py -- drive one motor directly: no WiFi, lidar, web page or timer.
# Stop main.py first (Thonny STOP), then in the Shell:
#
#   from motor_test import *
#   coils('az')             one coil at a time, slowly: feel for 4 even clicks
#   orders('az')            try the 3 possible coil wire orders, 45 deg each way
#   turn('az', 90)          quarter turn at 200 half-steps/s
#   turn('az', -90)         and back
#   turn('az', 90, 100)     same, slower
#
# Use 'alt' for the other motor.

import time
from machine import Pin
from shifter import Shifter

Pin(4, Pin.OUT, value=0)            # laser off
_s = Shifter(data=0, latch=1, clock=3)
_s.shift(0)

SEQ = (0b0001, 0b0011, 0b0010, 0b0110, 0b0100, 0b1100, 0b1000, 0b1001)
OFFSET = {'az': 0, 'alt': 4}        # same bits as lab10_v2.py
_phase = {'az': 0, 'alt': 0}

def coils(motor, cycles=3):
    """Energize coils 1-4 in turn, 0.7 s each."""
    try:
        for c in range(cycles):
            for i in range(4):
                print(motor, 'coil', i + 1)
                _s.shift(1 << (OFFSET[motor] + i))
                time.sleep(0.7)
    finally:
        _s.shift(0)

# Every other wiring order is one of these three, rotated or reversed.
ORDERS = ((0, 1, 2, 3), (0, 2, 1, 3), (0, 1, 3, 2))

def _word(bits, order):
    w = 0
    for i in range(4):
        if bits & (1 << i):
            w |= 1 << order[i]
    return w

def orders(motor, deg=45, speed=200):
    for i, order in enumerate(ORDERS):
        print('--- order', i + 1, order)
        time.sleep(2)
        turn(motor, deg, speed, order)
        turn(motor, -deg, speed, order)

def turn(motor, deg, speed=200, order=ORDERS[0]):
    """Turn `deg` degrees at `speed` half-steps per second, then release."""
    n = round(abs(deg) * 4096 / 360)
    d = 1 if deg > 0 else -1
    try:
        for _ in range(n):
            _phase[motor] = (_phase[motor] + d) % 8
            _s.shift(_word(SEQ[_phase[motor]], order) << OFFSET[motor])
            time.sleep_us(1000000 // speed)
        time.sleep(0.5)
    finally:
        _s.shift(0)
    print(motor, 'sent', n, 'half-steps =', deg, 'degrees')
