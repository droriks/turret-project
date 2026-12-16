# Find targets with the VL53L1X and report the motor angles to fire at.
#
# The lidar rides on the arm about 1 cm under the laser, facing the same way, so
# a target is fired on at the same motor angles it was seen at.
#
# A "target" is a run of readings noticeably closer than the readings on both
# sides of it; we fire at the middle of the run.

import asyncio
import math
import time

# --- tune these on the field --------------------------------------------------
ROWS = (0, 6, 12, 19)   # beam elevations to sweep, deg (+ = up)
SWEEP = 75              # sweep this far each side of the ring center, deg
STEP = 3                # deg between readings
JUMP_MM = 250           # a change bigger than this is an edge
FIRE_SECONDS = 5        # each firing event: rules require 5 s pulsed at 10 Hz
LOG = True              # print every reading
MAX_MM = 4000           # ignore anything farther than this
# Sensor region, 4 to 16.  16 sees farthest, with a 27 deg cone; smaller is a
# narrower cone (4 = 15 deg) but much shorter range.
ROI = 16
# Lidar aim error relative to the laser, deg, added when firing.
FIRE_AZ_TRIM = 0
FIRE_ALT_TRIM = 0

NOTHING = 100000        # stands for "no valid reading" (nothing in range)


def motor_angles(bearing, elev):
    """(az, alt) in degrees, before signs and trim, for a beam direction.
    bearing: from the ring center, + = left.  elev: + = up."""
    b, e = math.radians(bearing), math.radians(elev)
    az = math.asin(math.cos(e) * math.sin(b))
    alt = math.atan2(math.cos(e) * math.cos(b), math.sin(e))
    return math.degrees(az), math.degrees(alt)


def find_targets(row):
    """row: [(bearing, mm), ...] in sweep order.  Returns middle bearings."""
    hits = []
    start = None        # bearing where the current object began
    prev_b = prev_d = None
    for b, d in row:
        if prev_d is not None:
            if prev_d - d > JUMP_MM:                        # something nearer
                start = b
            elif d - prev_d > JUMP_MM and start is not None:  # it ended
                hits.append((start + prev_b) / 2)
                start = None
        prev_b, prev_d = b, d
    return hits


# --- hardware -----------------------------------------------------------------

def open_lidar():
    from machine import Pin, I2C
    import board441
    from vl53l1x import VL53L1X

    i2c = I2C(0, scl=Pin(board441.SCL), sda=Pin(board441.SDA), freq=400000)
    lidar = VL53L1X(i2c)                        # long distance mode
    lidar.writeReg(0x0087, 0x00)                # stop while reconfiguring
    lidar.writeReg16Bit(0x005E, 0x01CC)         # 100 ms timing budget, for range
    lidar.writeReg16Bit(0x0061, 0x01EA)
    period = int((lidar.readReg16Bit(0x00DE) & 0x3FF) * 105 * 1.075)   # 105 ms
    lidar.writeReg16Bit(0x006C, period >> 16)
    lidar.writeReg16Bit(0x006E, period & 0xFFFF)
    lidar.writeReg(0x0080, (ROI - 1) * 0x11)    # region width and height
    lidar.writeReg(0x007F, 199)                 # centered
    lidar.writeReg(0x0086, 0x01)
    lidar.writeReg(0x0087, 0x40)                # start ranging
    return lidar


async def measure(lidar):
    """A fresh distance in mm, or NOTHING."""
    for _ in range(2):      # the first one may have started while still moving
        lidar.writeReg(0x0086, 0x01)            # clear data-ready
        for _ in range(100):
            await asyncio.sleep_ms(5)
            if lidar.readReg(0x0031) & 1:
                break
        else:
            raise RuntimeError('lidar timed out')
    lidar.status = lidar.readReg(0x0089) & 0x1F
    lidar.mm = lidar.read() if lidar.status == 9 else None     # 9 = valid
    return NOTHING if lidar.mm is None else lidar.mm


async def scan(lidar, move, shoot):
    """Sweep every row, shooting each target as soon as its far edge is seen.
    move(bearing, elev) and shoot(bearing, elev, back) are coroutines; back is
    a bearing just behind the target, to approach it from.  Returns the number
    of targets shot."""
    count = int(2 * SWEEP / STEP) + 1
    bearings = [-SWEEP + i * STEP for i in range(count)]
    shots = 0
    for n, elev in enumerate(ROWS):
        row = []
        done = 0            # targets in this row already shot
        way = 1 if n % 2 == 0 else -1
        t0 = time.time()
        for b in bearings[::way]:
            await move(b, elev)
            d = await measure(lidar)
            if LOG:
                print('elev {} bearing {}: {} mm, status {}'.format(
                    elev, b, lidar.read(), lidar.readReg(0x0089) & 0x1F))
            if d > MAX_MM:
                d = NOTHING
            row.append((b, d))
            found = find_targets(row)
            if len(found) > done:
                done = len(found)
                shots += 1
                print('elev', elev, 'target at', found[-1])
                await shoot(found[-1], elev, found[-1] - way * STEP)
        print('elev', elev, 'done,', len(row), 'readings,', done, 'targets,',
              time.time() - t0, 's')
    return shots
