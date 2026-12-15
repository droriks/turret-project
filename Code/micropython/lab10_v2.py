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

from machine import Pin
from umqtt.simple import MQTTClient

import config
import wifi
from range441 import Ranges
from shifter import Shifter
from stepper_async_timer_shifter_lab8 import Stepper

LASER_PIN = 4           # laser gate (2N7000), HIGH = on

PUBLISH_MS = 2000       # time between publish events

# half-steps per degree, from the Lab 8 class (4096 half-steps / rev)
STEPS_PER_DEG = Stepper.STEPS_PER_REV / 360

class Turret:
    """Two axes and a laser"""

    def __init__(self, az, alt, laser_pin=LASER_PIN):
        self.az = az
        self.alt = alt
        self.laser = Pin(laser_pin, Pin.OUT)
        self.laser.value(0)             # LOW = off: start off

        self.firing = False
        self.message = ''
        self._task = None               # the move in flight
        self._shot = None               # the timed FIRE in flight
        self.notify = None              # set by Comms; call to push telemetry
        self.ranges = None              # lidar readings, set in main()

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
        self.laser.value(1)             # HIGH = on
        self.firing = True

    def laser_off(self):
        self.laser.value(0)             # LOW = off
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
        if self._busy(self._shot):
            self._shot.cancel()
        self._shot = None
        self._cancel_move()
        self.release()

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
        if self.ranges:
            telem.update(self.ranges.fields())   # distance_mm, lidar, ...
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
            "STATUS": lambda d: self.request_telemetry() # set flag; _tx_loop publishes (no network I/O in handler)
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
    s = Shifter(data=0, latch=1, clock=3)
    az = Stepper(s)             # bits 0-3
    alt = Stepper(s)            # bits 4-7
    az.zero()
    alt.zero()

    turret = Turret(az, alt)
    turret.ranges = Ranges()
    lidar_task = asyncio.create_task(turret.ranges.run())
    comms = Comms(turret)
    comms.start()

    while True:
        await asyncio.sleep(1)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    finally:
        Stepper.stop()
        asyncio.new_event_loop()