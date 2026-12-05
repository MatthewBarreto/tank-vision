"""Pico wiring and safety settings. Edit THIS file to match your wiring.

All values are PROPOSED defaults, not hardware-verified. Copy this file to the
Pico together with the other .py files in this folder (see tank-control/README.md).

Default wiring (one Pico + one DRV8833 per tank):
    GP2  -> DRV8833 AIN1   (left motor)     PWM slice 1A
    GP3  -> DRV8833 AIN2   (left motor)     PWM slice 1B
    GP4  -> DRV8833 BIN1   (right motor)    PWM slice 2A
    GP5  -> DRV8833 BIN2   (right motor)    PWM slice 2B
    GP6  -> DRV8833 nSLEEP (HIGH = enabled)
    GP14 -> turret pan servo signal         PWM slice 7A (optional)
    GP15 -> turret tilt servo signal        PWM slice 7B (optional)
    GND  -> DRV8833 GND and battery minus (common ground is REQUIRED)
"""

# --- Motor driver pins ---
LEFT_IN1 = 2
LEFT_IN2 = 3
RIGHT_IN1 = 4
RIGHT_IN2 = 5
SLEEP_PIN = 6          # set to None if your module ties nSLEEP high itself

# If a track drives backwards when commanded forward, flip its flag here
# (or swap the two motor wires on AOUT1/AOUT2). "Forward" depends on wiring.
LEFT_INVERT = False
RIGHT_INVERT = True    # motors face opposite ways on a tank; check on the bench

# --- PWM ---
# 1 kHz gives TT motors more low-speed torque with the DRV8833's fast-decay
# (PWM/LOW) scheme; raise to 20000 if the whine is annoying.
PWM_FREQ_HZ = 1000
# TT motors usually stall below roughly 30-45 % duty. Any non-zero command is
# mapped into MIN_DUTY..65535 so small commands still move the tank.
# Measure: raise until a track just starts turning on the floor.
MIN_DUTY = 22000       # ~34 %
MAX_DUTY = 65535       # lower this to cap top speed (e.g. 6 V motors on 7.4 V)
BRAKE_ON_ZERO = False  # False = coast (IN1=IN2=LOW) when stopped, True = brake

# --- Safety ---
COMMAND_TIMEOUT_MS = 500     # no command for this long -> motors stop
SLEW_PER_S = 4000            # max change in command units (+-1000) per second
# Hardware watchdog resets the Pico if main.py hangs. It CANNOT be stopped once
# started, so Thonny/mpremote will keep getting reset while it is on. Leave it
# off while developing; turn it on for competition.
USE_HARDWARE_WDT = False
HARDWARE_WDT_MS = 2000

# --- Turret servos (FS90 or similar) ---
TURRET_ENABLED = False
PAN_PIN = 14
TILT_PIN = 15
SERVO_MIN_US = 500     # pulse at 0 degrees; check your servo's datasheet
SERVO_MAX_US = 2400    # pulse at 180 degrees
PAN_LIMITS = (20, 160)  # degrees; keep the turret off its end stops
TILT_LIMITS = (60, 120)

# --- Serial ---
MAX_LINE = 64
