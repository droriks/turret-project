# ESP32-C3 / ENME 441. Numbers are GPIOs, not physical header numbers.
DATA = 0
LATCH = 1
CLOCK = 3
# The PCB hardwires /OE to GND. It does not need a GPIO.
DIODE_GATE = 4
SCL = 8
SDA = 9

def check_pins():
    used = (DATA, LATCH, CLOCK, SCL, SDA, DIODE_GATE)
    if len(set(used)) != len(used):
        raise ValueError("Duplicate GPIO in board441.py")

def prepare_bench():
    from machine import Pin
    check_pins()
    Pin(DIODE_GATE, Pin.OUT, value=0)
