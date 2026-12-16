# Sensor check: no motors, laser off.  Run from Thonny and move your hand or a
# box in front of the lidar.  Status 9 = good reading.
import time

import board441
import lidar_scan

board441.prepare_bench()
lidar = lidar_scan.open_lidar()
last = time.ticks_ms()
while True:
    lidar.writeReg(0x0086, 0x01)                # clear data-ready
    start = time.ticks_ms()
    while not lidar.readReg(0x0031) & 1:
        if time.ticks_diff(time.ticks_ms(), start) > 1000:
            raise RuntimeError('no data from lidar')
        time.sleep_ms(2)
    now = time.ticks_ms()
    print(lidar.read(), 'mm, status', lidar.readReg(0x0089) & 0x1F,
          ',', time.ticks_diff(now, last), 'ms')
    last = now
    time.sleep_ms(200)
