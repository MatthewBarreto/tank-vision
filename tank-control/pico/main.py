"""Pico (MicroPython) tank firmware: USB serial commands -> DRV8833.

Runs automatically on boot. Reads one ASCII command per line from USB serial
(see protocol.py), ramps toward the commanded speeds, and stops the motors if
the Pi goes quiet for COMMAND_TIMEOUT_MS. Onboard LED: slow blink = waiting /
timed out, fast blink = receiving commands.
"""
import sys
import time
import select

from machine import Pin

import config
import protocol
from motor_driver import DRV8833
from safety import CommandWatchdog, SlewLimiter

LOOP_MS = 10


def _led():
    try:
        return Pin("LED", Pin.OUT)   # Pico and Pico W
    except Exception:
        return Pin(25, Pin.OUT)      # very old firmware, plain Pico


def reply(text):
    sys.stdout.write(text + "\n")


def main():
    drive = DRV8833(config)
    drive.disable()
    turret = None
    if config.TURRET_ENABLED:
        from turret import Turret
        turret = Turret(config)
    wdt = None
    if config.USE_HARDWARE_WDT:
        from machine import WDT
        wdt = WDT(timeout=config.HARDWARE_WDT_MS)

    watchdog = CommandWatchdog(config.COMMAND_TIMEOUT_MS, diff=time.ticks_diff)
    slew = SlewLimiter(config.SLEW_PER_S)
    led = _led()
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)

    target = [0, 0]
    current = [0.0, 0.0]
    hold_brake = False
    buf = ""
    last = time.ticks_ms()
    last_led = last
    reply("READY tank-pico " + protocol.VERSION)

    while True:
        # Read whatever has arrived, one character at a time (non-blocking).
        while poll.poll(0):
            ch = sys.stdin.read(1)
            if ch in ("\n", "\r"):
                line, buf = buf, ""
                if not line:
                    continue
                try:
                    kind, args = protocol.parse(line)
                except ValueError as e:
                    reply("ERR " + str(e))
                    continue
                now = time.ticks_ms()
                if kind == "M":
                    target[0], target[1] = args
                    if args[0] or args[1]:
                        hold_brake = False
                    watchdog.feed(now)
                elif kind == "S":
                    hold_brake = False
                    target = [0, 0]
                    current = [0.0, 0.0]
                    drive.stop()
                    watchdog.feed(now)
                elif kind == "B":
                    hold_brake = True
                    target = [0, 0]
                    current = [0.0, 0.0]
                    drive.brake()
                    watchdog.feed(now)
                elif kind == "T":
                    if turret is None:
                        reply("ERR turret disabled")
                    else:
                        turret.point(*args)
                elif kind == "P":
                    reply("PONG %d %d %d" % (int(current[0]), int(current[1]), watchdog.timeouts))
            elif len(buf) < config.MAX_LINE:
                buf += ch
            else:
                buf = ""
                reply("ERR line too long")

        now = time.ticks_ms()
        dt = time.ticks_diff(now, last)
        last = now

        if watchdog.check(now):
            reply("TIMEOUT")
        if watchdog.expired(now):
            # Stop immediately (no ramp) and let the driver sleep.
            target = [0, 0]
            if current[0] or current[1]:
                current = [0.0, 0.0]
                drive.disable()
        elif hold_brake:
            drive.brake()
        else:
            current[0] = slew.step(current[0], target[0], dt)
            current[1] = slew.step(current[1], target[1], dt)
            drive.drive(int(current[0]), int(current[1]))

        blink_ms = 500 if watchdog.expired(now) else 100
        if time.ticks_diff(now, last_led) >= blink_ms:
            led.toggle()
            last_led = now
        if wdt is not None:
            wdt.feed()
        time.sleep_ms(LOOP_MS)


try:
    main()
finally:
    # Any crash or Ctrl-C: make sure the tracks are not left running.
    try:
        DRV8833(config).disable()
    except Exception:
        pass
