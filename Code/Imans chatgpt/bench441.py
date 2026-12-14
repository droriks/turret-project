"""ENME 441 interim bench. Uses the team's config.py and Lab 8 motor modules."""
import asyncio
import json
import time

import board441 as pins
from field441 import read_board_field
from range441 import Ranges

APP = "enme441-bench-1"
PUBLISH_MS = 1000

class MotorCheck:
    def __init__(self):
        self.state = "idle"
        self.task = None
        self.driver = None

    def release(self):
        if self.driver is not None:
            self.driver.stop()
        self.driver = None

    async def cycle(self, axis):
        """One fixed outward movement, pause, and return on one winding group."""
        if axis not in ("az", "alt"):
            raise ValueError("Choose az or alt")
        try:
            from shifter import Shifter
            from stepper_async_timer_shifter_lab8 import Stepper
            pins.prepare_bench()
            Stepper.reset()
            self.driver = Stepper
            shifter = Shifter(data=pins.DATA, latch=pins.LATCH, clock=pins.CLOCK)
            shifter.shift(0)
            Stepper.start(freq=250)
            # The onboard shifter sends bit 0 first, which lands on QH.
            # Software bits 0..3 reach QH..QE (az); 4..7 reach QD..QA (alt).
            az = Stepper(shifter)
            alt = Stepper(shifter)
            motor = az if axis == "az" else alt
            self.state = axis + " outward"
            await motor.rotate(8)
            self.state = axis + " holding"
            await asyncio.sleep_ms(900)
            self.state = axis + " returning"
            await motor.rotate(-8)
            self.state = axis + " cycle finished"
        except Exception as exc:
            self.state = "motor error: " + str(exc)
            print(self.state)
        finally:
            self.release()
            self.task = None

    def start(self, axis):
        if self.task is None:
            self.task = asyncio.create_task(self.cycle(axis))

    async def stop(self):
        task = self.task
        if task is None:
            return
        task.cancel()
        self.release()
        try:
            await task
        except asyncio.CancelledError:
            pass
        self.task = None
        self.state = "stopped"

class Bench:
    def __init__(self):
        self.motor = MotorCheck()
        self.ranges = Ranges()
        self.session = None
        self.axis = None
        self.stop_pending = False
        self.field_pending = False
        self.dirty = True
        self.message = "ready"

    def on_message(self, topic, payload):
        # Called inside umqtt.check_msg(). Only validate and set flags here.
        try:
            if len(payload) > 256:
                raise ValueError("Command exceeds 256 bytes")
            data = json.loads(payload.decode("utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Expected a JSON object")
            cmd = data.get("cmd")
            if cmd == "STOP":
                self.axis = None
                self.stop_pending = True
                self.message = "stop requested"
            elif cmd == "STATUS":
                pass
            elif cmd == "FIELD":
                self.field_pending = True
            elif cmd == "MOTOR_CHECK":
                if not self.session or data.get("session") != self.session:
                    raise ValueError("Wait for current bench telemetry")
                axis = data.get("axis")
                if axis not in ("az", "alt"):
                    raise ValueError("Choose az or alt")
                if self.stop_pending or self.axis or self.motor.task is not None:
                    raise ValueError("Motor check busy")
                self.axis = axis
                self.message = "accepted " + axis
            else:
                raise ValueError("Bench commands: STATUS, FIELD, MOTOR_CHECK, STOP")
        except (ValueError, TypeError) as exc:
            self.message = str(exc)
        self.dirty = True

    async def service_motion(self):
        if self.stop_pending:
            self.stop_pending = False
            self.axis = None
            await self.motor.stop()
            self.message = "stopped"
        elif self.axis:
            axis = self.axis
            self.axis = None
            self.motor.start(axis)

    def telemetry(self):
        packet = self.ranges.fields()
        packet.update({"app": APP, "session": self.session,
                       "motor": self.motor.state, "busy": self.motor.task is not None,
                       "message": self.message, "uptime": time.ticks_ms()})
        return packet

    def field_packet(self):
        try:
            name, field = read_board_field()
            return {"file": name, "field": field}
        except (OSError, ValueError, TypeError) as exc:
            return {"error": "Field file: " + str(exc)}

async def join_wifi(wlan, networks):
    wlan.active(True)
    while not wlan.isconnected():
        for ssid, password in networks:
            try:
                wlan.connect(ssid, password)
                for _ in range(40):
                    await asyncio.sleep_ms(250)
                    if wlan.isconnected():
                        print("Wi-Fi up")
                        return
            except OSError:
                pass
            if not wlan.isconnected():
                try:
                    wlan.disconnect()
                except OSError:
                    pass
        print("Wi-Fi retry")
        await asyncio.sleep_ms(2000)

def as_bytes(value):
    return value if isinstance(value, bytes) else value.encode()

def new_client(config):
    from umqtt.simple import MQTTClient
    return MQTTClient(
        client_id=as_bytes(config.TERPMAIL_USERNAME),
        server=config.MQTT_BROKER, port=config.MQTT_PORT,
        user=as_bytes(config.MQTT_USER), password=as_bytes(config.MQTT_PASS),
        keepalive=20, ssl=True, ssl_params={"server_hostname": config.MQTT_BROKER})

async def serve(bench):
    import config
    import network
    import os
    import binascii
    wlan = network.WLAN(network.STA_IF)
    status = as_bytes(config.TOPIC_STATUS)
    sensor = as_bytes(config.TOPIC_SENSOR)
    commands = as_bytes(config.TOPIC_COMMANDS)
    field_topic = as_bytes("enme441/%s/field" % config.TERPMAIL_USERNAME)
    while True:
        client = None
        try:
            await join_wifi(wlan, config.WIFI_NETWORKS)
            client = new_client(config)
            client.set_callback(bench.on_message)
            client.set_last_will(status, b"offline", retain=True)
            try:
                client.connect(timeout=5)
            except TypeError as exc:
                # Older course copies of umqtt.simple have no timeout argument.
                if "keyword" not in str(exc) and "argument" not in str(exc):
                    raise
                client.connect()
            bench.session = binascii.hexlify(os.urandom(6)).decode()
            client.subscribe(commands)
            client.publish(status, b"online", retain=True)
            print("MQTT online:", config.TOPIC_SENSOR)
            last_tx = None
            previous_motor = None
            while wlan.isconnected():
                client.check_msg()
                await bench.service_motion()
                if bench.field_pending:
                    bench.field_pending = False
                    packet = bench.field_packet()
                    client.publish(field_topic, json.dumps(packet).encode())
                now = time.ticks_ms()
                if (bench.dirty or bench.motor.state != previous_motor or last_tx is None
                        or time.ticks_diff(now, last_tx) >= PUBLISH_MS):
                    bench.dirty = False
                    previous_motor = bench.motor.state
                    client.publish(sensor, json.dumps(bench.telemetry()).encode())
                    last_tx = now
                await asyncio.sleep_ms(40)
        except (OSError, ValueError, TypeError, RuntimeError, ImportError) as exc:
            print("MQTT/Wi-Fi:", type(exc).__name__, str(exc))
        except Exception as exc:
            # umqtt.simple uses its own MQTTException for broker refusals.
            print("MQTT:", type(exc).__name__, str(exc))
        finally:
            bench.session = bench.axis = None
            bench.field_pending = bench.stop_pending = False
            # Close the transport directly so the broker publishes the last will.
            if client is not None and getattr(client, "sock", None) is not None:
                try:
                    client.sock.close()
                except OSError:
                    pass
            await bench.motor.stop()
        await asyncio.sleep_ms(2500)

async def main(bench):
    pins.prepare_bench()
    print("ENME 441 bench | SCL", pins.SCL, "| SDA", pins.SDA)
    ranging = asyncio.create_task(bench.ranges.run())
    try:
        await serve(bench)
    finally:
        ranging.cancel()
        try:
            await ranging
        except asyncio.CancelledError:
            pass

def run():
    bench = Bench()
    try:
        asyncio.run(main(bench))
    finally:
        bench.motor.release()
        asyncio.new_event_loop()

def local_motor(axis):
    """Run from the Thonny shell with main.py stopped and the diode unplugged."""
    motor = MotorCheck()
    try:
        asyncio.run(motor.cycle(axis))
        print(motor.state)
    finally:
        motor.release()
        asyncio.new_event_loop()

async def _local_range():
    ranges = Ranges()
    worker = asyncio.create_task(ranges.run())
    try:
        while True:
            await asyncio.sleep_ms(500)
            print(ranges.fields())
    finally:
        worker.cancel()
        try:
            await worker
        except asyncio.CancelledError:
            pass

def local_range():
    try:
        asyncio.run(_local_range())
    finally:
        asyncio.new_event_loop()
