# main.py
#
# Runs automatically at ESP32 boot (boot.py --> main.py)
#
# Thonny will miss the initial boot sequence when first plugging in
# the ESP32. To see output from main.py in the Thonny shell, hit
# STOP then ctrl-D for a soft reboot without losing serial connection.

import time
import asyncio
import board441

board441.prepare_bench()        # laser off before anything else

import lab10_v2

for _ in range(3):
    print('.', end='')
    time.sleep(0.2)
print('ESP32 C3 SuperMini booted up\n')

try:
    asyncio.run(lab10_v2.main())
finally:
    board441.prepare_bench()    # laser off if the program stops or crashes
    lab10_v2.Stepper.stop()
    asyncio.new_event_loop()
