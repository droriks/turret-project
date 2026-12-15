# board441.py -- everything specific to our PCB, in one place.
# ESP32-C3 / ENME 441. Numbers are GPIOs, not physical header numbers.

DATA = 0                # 74HC595 SER   (pin 14)
LATCH = 1               # 74HC595 RCLK  (pin 12)
CLOCK = 3               # 74HC595 SRCLK (pin 11)
# The PCB hardwires /OE to GND and /SRCLR to 3.3 V. They do not need GPIOs.
DIODE_GATE = 4          # laser MOSFET gate (Q1), HIGH = laser on
SCL = 8                 # lidar (J4). GPIO8/9 are boot-strapping pins:
SDA = 9                 # if the board won't boot with the lidar on, that's why.


def check_pins():
    used = (DATA, LATCH, CLOCK, SCL, SDA, DIODE_GATE)
    if len(set(used)) != len(used):
        raise ValueError("Duplicate GPIO in board441.py")


def prepare_bench():
    """Laser off.  Safe to call any time."""
    from machine import Pin
    check_pins()
    Pin(DIODE_GATE, Pin.OUT, value=0)


# -----------------------------------------------------------------------------
# Motor wiring fix
#
# The PCB traces between U2 (74HC595) and U3 (ULN2803) run straight across,
# but the two chips number their pins in opposite directions, so the board
# really connects:
#     QA->I1  QB->I8  QC->I7  QD->I6  QE->I5  QF->I4  QG->I3  QH->I2
# and the ULN2803 outputs go:
#     O1-O4 -> J1 pins 2-5 (az motor)     O5-O8 -> J2 pins 2-5 (alt motor)
#
# So the 595 output that actually reaches each motor coil is:
COIL_TO_Q = (0, 7, 6, 5,    # az  coils A-D (J1 pins 2-5): QA, QH, QG, QF
             4, 3, 2, 1)    # alt coils A-D (J2 pins 2-5): QE, QD, QC, QB
# (0 = QA ... 7 = QH)
#
# The Stepper class writes az coils A-D on bits 0-3 and alt coils A-D on
# bits 4-7.  Without this fix, each motor gets 1 of its own coil signals
# and 3 of the other motor's: both buzz when only one is told to move, and
# both undershoot when they move different amounts.
# -----------------------------------------------------------------------------

class BoardShifter:
    """Wraps Shifter so each coil bit reaches the 595 output wired to it.

    shifter.py sends word bit 0 first, so after 8 clocks bit 0 sits in QH:
    word bit k ends up on output Q[7 - k].  The lookup table accounts for
    that and for the crossed traces.  Built once, so shift() never allocates
    (it runs inside the Stepper timer callback).
    """

    def __init__(self, shifter):
        self._s = shifter
        lut = bytearray(256)
        for word in range(256):
            out = 0
            for i in range(8):
                if (word >> i) & 1:
                    out |= 1 << (7 - COIL_TO_Q[i])
            lut[word] = out
        self._lut = lut

    def shift(self, word, num_bits=8):
        self._s.shift(self._lut[word & 0xFF], num_bits)


def make_shifter():
    """The shift register, with the wiring fix applied."""
    from shifter import Shifter
    check_pins()
    return BoardShifter(Shifter(data=DATA, latch=LATCH, clock=CLOCK))
