# =============================================================================
# ENME 441 - Lab 10: Brokered communication
#
# Team: NAME 1, NAME 2, NAME 3
#
# Two rules:
#   - _on_message() runs inside check_msg().  No handler may await, sleep, or
#     do network I/O.  Set an attribute or create a task.
#   - Nothing here may call time.sleep().
# =============================================================================

import asyncio
import json
import time
import math
import gc

from machine import Pin
from umqtt.simple import MQTTClient

import config
import wifi
import board441
from stepper_async_timer_shifter_lab8 import Stepper

LASER_PIN = board441.DIODE_GATE   # GPIO4 -> Q1 gate
LASER_ON = 1            # Q1 is an N-channel MOSFET: gate HIGH = laser on
LASER_OFF = 0

PUBLISH_MS = 2000       # time between publish events

POSITIONS_URL = "https://mml.umd.edu/enme441/positions.json"
FIRE_SECONDS = 1.0      # how long to fire at each target

# Half-steps per second for both motors.  833 is the Lab 8 default.  A
# 28BYJ-48 at 5 V gets unreliable around this speed under load: if a motor
# still comes up short after the wiring fix, try 600 or 500.
MOTOR_STEP_FREQ = 833

# Flip to -1 if an axis turns the wrong way.  Check with small JOGs:
# +az should turn counterclockwise seen from above, +alt should tilt up.
AZ_SIGN = 1
ALT_SIGN = 1

# half-steps per degree, from the Lab 8 class (4096 half-steps / rev)
STEPS_PER_DEG = Stepper.STEPS_PER_REV / 360


# --- Aiming helpers ----------------------------------------------------------

def aim_at(theta_me, theta_target, r, h_me=0, h_target=0):
    """Azimuth and altitude (degrees) from us to a target on the same circle.
    Azimuth 0 = pointing at the center, positive = counterclockwise."""
    d = (theta_target - theta_me) % (2 * math.pi)
    az = math.degrees(d / 2 - math.pi / 2)
    dist = 2 * r * math.sin(d / 2)
    alt = math.degrees(math.atan2(h_target - h_me, dist))
    return az, alt


def fetch_positions():
    """Download positions.json.  Call only from main(), never from a handler."""
    try:
        import requests
    except ImportError:
        import urequests as requests      # older MicroPython
    resp = requests.get(POSITIONS_URL)
    try:
        return resp.json()
    finally:
        resp.close()


def target_list(data):
    """(name, theta, z) for every opponent turret and every globe."""
    # height of the spot to hit on another turret; defaults to laser height
    turret_h = getattr(config, 'TURRET_TARGET_HEIGHT', config.LASER_HEIGHT)
    out = []
    for name, t in data['turrets'].items():
        if name != config.TEAM_NAME:
            out.append((name, t['theta'], turret_h))
    globes = data['globes']
    items = globes.items() if isinstance(globes, dict) else enumerate(globes)
    for name, g in items:
        out.append(('globe ' + str(name), g['theta'], g['z']))
    return out


class Turret:
    """Two axes and a laser"""

    def __init__(self, az, alt, laser_pin=LASER_PIN):
        self.az = az
        self.alt = alt
        self.laser = Pin(laser_pin, Pin.OUT)
        self.laser.value(LASER_OFF)     # start off

        self.firing = False
        self.message = ''
        self._task = None               # the move in flight
        self._shot = None               # the timed FIRE in flight
        self.notify = None              # set by Comms; call to push telemetry

        self.positions = None           # positions.json, once downloaded
        self._round = None              # the auto-aim sequence in flight

    # --- helpers -------------------------------------------------------------

    def _axis(self, name):
        if name == 'az':
            return self.az
        if name == 'alt':
            return self.alt
        raise ValueError('axis must be "az" or "alt"')

    def _busy(self, t):
        return t is not None and not t.done()

    def _cancel_move(self):
        if self._busy(self._task):
            self._task.cancel()
        self._task = None

    def _start_move(self, moves, relative):
        """moves = ((motor, degrees), ...).  Cancel any move in flight,
        start this one as a background task, return immediately."""
        self._cancel_move()
        self._task = asyncio.create_task(self._move(moves, relative))

    async def _move(self, moves, relative):
        try:
            # Await Lab 8's _move_group coroutine DIRECTLY (not go_together,
            # which wraps it in a separate task).  That way, cancelling
            # self._task cancels the group move itself, and its `finally`
            # releases the motor locks.  Through go_together, a cancelled
            # move would keep holding the locks and every later move would
            # hang.
            await Stepper._move_group(moves, relative)
        finally:
            if self.notify:
                self.notify()

    # --- laser ---------------------------------------------------------------

    def laser_on(self):
        self.laser.value(LASER_ON)
        self.firing = True

    def laser_off(self):
        self.laser.value(LASER_OFF)
        self.firing = False

    async def _fire(self, seconds):
        try:
            self.laser_on()
            await asyncio.sleep(seconds)
        finally:
            self.laser_off()            # an aborted shot still goes dark

    def fire(self, seconds=None):
        """Laser on for exactly `seconds`, then off."""
        if seconds is None:
            seconds = 1
        if self._busy(self._shot):
            self._shot.cancel()
        self._shot = asyncio.create_task(self._fire(float(seconds)))

    # --- motion --------------------------------------------------------------

    def goto(self, az=None, alt=None):
        """Absolute move.  Both axes must arrive together."""
        az = self.az.angle if az is None else float(az)   # missing axis holds
        alt = self.alt.angle if alt is None else float(alt)
        self._start_move(((self.az, az), (self.alt, alt)), relative=False)

    def jog(self, axis, deg):
        """Relative move, degrees."""
        self._start_move(((self._axis(axis), float(deg)),), relative=True)

    def step(self, axis, steps):
        """Relative move, raw half-steps."""
        self.jog(axis, int(steps) / STEPS_PER_DEG)

    def zero(self, axis=None):
        """Current position becomes 0 deg, for one axis or both."""
        if axis is None:
            self.az.zero()
            self.alt.zero()
        else:
            self._axis(axis).zero()

    def release(self):
        self.az.release()
        self.alt.release()

    def stop(self):
        """Abort everything.  Laser off first."""
        self.laser_off()
        if self._busy(self._round):
            self._round.cancel()
        self._round = None
        if self._busy(self._shot):
            self._shot.cancel()
        self._shot = None
        self._cancel_move()
        self.release()

    # --- auto-aim ------------------------------------------------------------

    def start_round(self):
        """Aim at and fire on every target in turn, as a background task."""
        if self.positions is None:
            self.message = 'No positions loaded'
            return
        if self._busy(self._round):
            self._round.cancel()
        self._round = asyncio.create_task(self._run_round())

    async def _run_round(self):
        me = self.positions['turrets'][config.TEAM_NAME]
        for name, theta, z in target_list(self.positions):
            az, alt = aim_at(me['theta'], theta, me['r'],
                             config.LASER_HEIGHT, z)
            self.message = 'Aiming at ' + name
            self.goto(AZ_SIGN * az, ALT_SIGN * alt)
            await asyncio.sleep_ms(50)
            while self._busy(self._task):       # wait for the move to finish
                await asyncio.sleep_ms(20)
            self.fire(FIRE_SECONDS)
            await asyncio.sleep(FIRE_SECONDS + 0.2)
        self.message = 'Round complete'

    # --- state ---------------------------------------------------------------

    def telemetry(self):
        """Return a dict describing the current state."""
        if self.message:
            message = self.message
        else:
            message = 'No message'
        if self._task and not self._task.done():
            busy = True
        else:
            busy = False

        telem = {
            'az' : self.az.angle,
            'alt' : self.alt.angle,
            'firing' : self.firing,
            'busy' : busy,
            'message' : message

        }
        return telem

class Comms:
    """HiveMQ <-> Turret."""

    def __init__(self, turret):
        self.turret = turret
        self.client = None
        self.connected = False
        self.send_now = False           # flag: publish telemetry ASAP

        turret.notify = self.request_telemetry

        self.dispatch = {
            # 'CMD': lambda d: ...,
            "LASER_ON": lambda d: self.turret.laser_on(), # hardware cmd
            "LASER_OFF": lambda d: self.turret.laser_off(), # hardware cmd
            "FIRE": lambda d: self.turret.fire(d.get('seconds', 1)), # fire() creates its own task; defaults to 1 s
            "GOTO": lambda d: self.turret.goto(d.get('az'), d.get('alt')), # goto() creates its own task
            "JOG": lambda d: self.turret.jog(d['axis'], d['deg']), # relative move, degrees
            "STEP": lambda d: self.turret.step(d['axis'], d['steps']), # relative move, half-steps
            "ZERO": lambda d: self.turret.zero(d.get('axis')), # optional-argument cmd
            "STOP": lambda d: self.turret.stop(), # hardware cmd
            "STATUS": lambda d: self.request_telemetry(), # set flag; _tx_loop publishes (no network I/O in handler)
            "START": lambda d: self.turret.start_round() # run the auto-aim sequence again
        }

    # --- connection ----------------------------------------------------------

    def connect(self):
        """TLS connect, last will, subscribe, announce."""


        self.client = MQTTClient(
            client_id=config.TERPMAIL_USERNAME,
            server=config.MQTT_BROKER,
            port=config.MQTT_PORT,
            user=config.MQTT_USER,
            password=config.MQTT_PASS,
            keepalive=20,
            ssl=True,
            ssl_params={"server_hostname": config.MQTT_BROKER}
        )


        self.client.set_callback(self._on_message)


        self.client.set_last_will(
            config.TOPIC_STATUS.encode(),
            b"offline",
            retain=True
        )


        self.client.connect()
        self.client.subscribe(config.TOPIC_COMMANDS.encode())


        self.client.publish(
            config.TOPIC_STATUS.encode(),
            b"online",
            retain=True
        )

        self.connected = True
        print("MQTT connected:", config.TOPIC_COMMANDS)



    # --- incoming ------------------------------------------------------------

    def _on_message(self, topic, msg):
        """umqtt callback.  Runs inside check_msg(), so keep it short."""
        try:
            data = json.loads(msg.decode('utf-8')) # converts from bytes to string, from string to dict
            cmd = data.get('cmd', '').upper() # look up cmd, default to '', convert to uppercase

            if cmd in self.dispatch: # check if cmd in dispatch table
                self.turret.message = '' # clears out text
                self.dispatch[cmd](data) # finds lambda function for cmd & executes

            else:
                self.turret.message = f"Unknown cmd: {cmd}" # return error if unknown cmd

        except Exception as e: # checks for try: error
            self.turret.message = f"Malformed payload: {e}" # inform user what error popped up, avoiding crash

    async def _rx_loop(self):
        """Poll the broker forever."""
        while True: # infinite loop
            if self.connected and self.client: # check if connected to WIFI and broker
                try: # avoids crash if wifi/broker disconnects
                    self.client.check_msg() # checks for message in broker
                except Exception as e: # catches any errors if check_msg() fails
                    print("RX error:", e) # inform user of error in console
                    self.connected = False # stop the loop
            await asyncio.sleep_ms(20) # checks every 20 ms to save computing power

    # --- outgoing ------------------------------------------------------------

    def request_telemetry(self):
        """Safe to call from a handler: just sets a flag for _tx_loop."""
        self.send_now = True

    def publish_telemetry(self):
        """Send one telemetry packet on the sensor topic."""
        if self.connected and self.client: # ensures connection
            try:
                payload = json.dumps(self.turret.telemetry()) # calls telemetry() to convert dict to JSON
                self.client.publish(config.TOPIC_SENSOR, payload) # transmit JSON string to topic in MQTT
            except Exception as e: # return error, remove connection
                print("TX error:", e)
                self.connected = False

    async def _tx_loop(self):
        """Publish telemetry every PUBLISH_MS forever."""
        last = time.ticks_ms()
        while True: # "forever"
            now = time.ticks_ms()
            # publish on schedule, or early if STATUS / a finished move asked
            if self.send_now or time.ticks_diff(now, last) >= PUBLISH_MS:
                self.send_now = False
                last = now
                self.publish_telemetry()
            await asyncio.sleep_ms(50) # short naps keep STATUS responsive

    # --- entry point ---------------------------------------------------------

    def start(self):
        """Launch both loops as tasks.  Returns immediately."""
        if self.connected:
            return

        self.connect()

        asyncio.create_task(self._rx_loop())
        asyncio.create_task(self._tx_loop())

async def main():
    wifi.connect()

    Stepper.reset()
    Stepper.STEP_FREQ = MOTOR_STEP_FREQ     # read when the first motor starts the timer
    s = board441.make_shifter()             # includes the PCB wiring fix
    az = Stepper(s)             # bits 0-3
    alt = Stepper(s)            # bits 4-7
    az.zero()
    alt.zero()

    turret = Turret(az, alt)

    try:
        turret.positions = fetch_positions()
        print("Loaded", len(turret.positions['turrets']), "turrets")
    except Exception as e:
        print("Could not load positions:", e)
    gc.collect()                # free memory before the MQTT TLS connection

    comms = Comms(turret)
    try:
        comms.start()
    except Exception as e:      # still run the round without MQTT
        print("MQTT failed, running without it:", e)
    turret.start_round()        # aim automatically on boot

    while True:
        await asyncio.sleep(1)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    finally:
        Stepper.stop()
        asyncio.new_event_loop()
