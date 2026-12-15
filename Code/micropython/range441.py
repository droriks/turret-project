"""VL53L1X continuous ranging via 16-bit register addresses (MicroPython)."""
# Register defaults and calibration sequence adapted from Adafruit's MIT driver.
# See licenses/Adafruit_VL53L1X.txt in the distribution.
# SPDX-FileCopyrightText: 2017 Scott Shawcroft for Adafruit Industries
# SPDX-FileCopyrightText: 2021 Carter Nelson for Adafruit Industries
# SPDX-License-Identifier: MIT
import asyncio
import time
from machine import Pin, SoftI2C

import board441 as pins

ADDR = 0x29
ID = 0x010F
MODE = 0x0087
READY = 0x0031
CLEAR = 0x0086
STATUS = 0x0089
RANGE = 0x0096
INIT = (
    b"\x00\x00\x00\x01\x02\x00\x02\x08\x00\x08\x10\x01"
    b"\x01\x00\x00\x00\x00\xff\x00\x0f\x00\x00\x00\x00"
    b"\x00\x20\x0b\x00\x00\x02\x0a\x21\x00\x00\x05\x00"
    b"\x00\x00\x00\xc8\x00\x00\x38\xff\x01\x00\x08\x00"
    b"\x00\x01\xcc\x0f\x01\xf1\x0d\x01\x68\x00\x80\x08"
    b"\xb8\x00\x00\x00\x00\x0f\x89\x00\x00\x00\x00\x00"
    b"\x00\x00\x01\x0f\x0d\x0e\x0e\x00\x00\x02\xc7\xff"
    b"\x9b\x00\x00\x00\x01\x00\x00"
)

def make_bus():
    pins.check_pins()
    return SoftI2C(sda=Pin(pins.SDA), scl=Pin(pins.SCL),
                   freq=100000, timeout=20000)

def probe():
    """Thonny check. Run with the bench application stopped."""
    bus = make_bus()
    found = bus.scan()
    print("SCL GPIO%d / SDA GPIO%d:" % (pins.SCL, pins.SDA),
          [hex(addr) for addr in found])
    if ADDR in found:
        ident = bus.readfrom_mem(ADDR, ID, 2, addrsize=16)
        print("Device ID: %02X%02X (VL53L1X: EACC)" % (ident[0], ident[1]))
        return ident == b"\xea\xcc"
    return False

class Sensor:
    def __init__(self, bus):
        self.bus = bus

    def read(self, reg, size=1):
        return self.bus.readfrom_mem(ADDR, reg, size, addrsize=16)

    def write(self, reg, data):
        self.bus.writeto_mem(ADDR, reg, data, addrsize=16)

    async def wait_ready(self):
        start = time.ticks_ms()
        while (self.read(READY)[0] & 1) != self.ready_level:
            if time.ticks_diff(time.ticks_ms(), start) >= 1000:
                raise OSError("no data-ready frame for 1 s")
            await asyncio.sleep_ms(15)

    async def start(self):
        self.write(MODE, b"\x00")
        self.write(0x002D, INIT)
        self.ready_level = 0 if self.read(0x0030)[0] & 0x10 else 1
        self.write(MODE, b"\x40")
        await self.wait_ready()
        self.write(CLEAR, b"\x01")
        self.write(MODE, b"\x00")
        self.write(0x0008, b"\x09")
        self.write(0x000B, b"\x00")
        # The initialization block selects long mode, with a 50 ms budget here.
        self.write(0x005E, b"\x00\xad")
        self.write(0x0061, b"\x00\xc6")
        self.write(MODE, b"\x40")

    async def sample(self):
        await self.wait_ready()
        raw_status = self.read(STATUS)[0] & 0x1F
        mm = None
        if raw_status == 9:
            buf = self.read(RANGE, 2)
            mm = buf[0] * 256 + buf[1]
        self.write(CLEAR, b"\x01")
        return mm, raw_status

class Ranges:
    def __init__(self):
        self.mm = None
        self.status = None
        self.last_frame = None
        self.frames = 0
        self.state = "starting"

    async def run(self):
        while True:
            sensor = None
            recognized = False
            try:
                sensor = Sensor(make_bus())
                # Only send configuration and stop writes to a verified model.
                ident = sensor.read(ID, 2)
                if ident != b"\xea\xcc":
                    raise ValueError("wrong model at 0x29: %02X%02X" % (ident[0], ident[1]))
                recognized = True
                await sensor.start()
                while True:
                    self.mm, self.status = await sensor.sample()
                    self.last_frame = time.ticks_ms()
                    self.frames += 1
                    self.state = "valid" if self.mm is not None else "invalid return"
                    await asyncio.sleep_ms(15)
            except (OSError, ValueError) as exc:
                self.state = "LiDAR: " + str(exc)
                self.mm = self.status = self.last_frame = None
            finally:
                if recognized:
                    try:
                        sensor.write(MODE, b"\x00")
                    except OSError:
                        pass
            await asyncio.sleep_ms(2000)

    def fields(self):
        age = (None if self.last_frame is None else
               time.ticks_diff(time.ticks_ms(), self.last_frame))
        stale = age is not None and (age < 0 or age > 1000)
        return {
            "distance_mm": None if stale else self.mm,
            "lidar": "stale" if stale else self.state,
            "range_status": self.status,
            "frame_age_ms": age,
            "frames": self.frames,
        }
