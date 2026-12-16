# Homing check: raise the alt arm 90 deg from the floor stop.  Laser off.
# Rest the arm on the stop, then run from Thonny.  It should end up vertical.
import asyncio

import board441
from stepper_async_timer_shifter_lab8 import Stepper

LIFT = -90          # motor deg.  Negative raises the arm (same as ALT_SIGN)


async def main():
    Stepper.reset()
    Stepper.STEP_FREQ = 500             # slower than normal, so no missed steps
    s = board441.make_shifter()
    az = Stepper(s)                     # not moved, but alt must be made second
    alt = Stepper(s)
    await alt.rotate(LIFT)


board441.prepare_bench()
try:
    asyncio.run(main())
    input('Check the arm, then press Enter to release the motor')
finally:
    Stepper.stop()
    asyncio.new_event_loop()
