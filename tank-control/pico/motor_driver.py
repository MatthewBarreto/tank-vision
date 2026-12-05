"""DRV8833 control with machine.PWM.

Per motor (IN1, IN2):
    PWM, LOW  -> forward      LOW, PWM -> reverse
    LOW, LOW  -> coast        HIGH, HIGH -> brake
"Forward" depends on wiring; use the *_INVERT flags in config.py.

channel_duties() is pure so it is unit-tested on a PC; the classes import
`machine` only when constructed, on the Pico.
"""

DUTY_FULL = 65535


def channel_duties(cmd, cmd_max=1000, min_duty=0, max_duty=DUTY_FULL,
                   invert=False, brake_on_zero=False):
    """Map a command -cmd_max..cmd_max to (in1_duty, in2_duty) in 0..65535.

    Any non-zero command is scaled into min_duty..max_duty so small commands
    still overcome motor stiction.
    """
    cmd = max(-cmd_max, min(cmd_max, cmd))
    if invert:
        cmd = -cmd
    if cmd == 0:
        return (DUTY_FULL, DUTY_FULL) if brake_on_zero else (0, 0)
    mag = abs(cmd) / cmd_max
    duty = int(min_duty + mag * (max_duty - min_duty) + 0.5)
    duty = max(0, min(DUTY_FULL, duty))
    return (duty, 0) if cmd > 0 else (0, duty)


class Motor:
    def __init__(self, in1_pin, in2_pin, freq, invert=False):
        from machine import Pin, PWM
        self.in1 = PWM(Pin(in1_pin))
        self.in2 = PWM(Pin(in2_pin))
        self.in1.freq(freq)
        self.in2.freq(freq)
        self.invert = invert
        self.write(0, 0)

    def write(self, d1, d2):
        self.in1.duty_u16(d1)
        self.in2.duty_u16(d2)


class DRV8833:
    def __init__(self, cfg):
        from machine import Pin
        self.cfg = cfg
        self.left = Motor(cfg.LEFT_IN1, cfg.LEFT_IN2, cfg.PWM_FREQ_HZ, cfg.LEFT_INVERT)
        self.right = Motor(cfg.RIGHT_IN1, cfg.RIGHT_IN2, cfg.PWM_FREQ_HZ, cfg.RIGHT_INVERT)
        self.sleep = Pin(cfg.SLEEP_PIN, Pin.OUT, value=0) if cfg.SLEEP_PIN is not None else None

    def _apply(self, motor, cmd, brake):
        c = self.cfg
        motor.write(*channel_duties(int(cmd), 1000, c.MIN_DUTY, c.MAX_DUTY, motor.invert, brake))

    def drive(self, left, right):
        if self.sleep is not None and (left or right):
            self.sleep.value(1)
        self._apply(self.left, left, self.cfg.BRAKE_ON_ZERO)
        self._apply(self.right, right, self.cfg.BRAKE_ON_ZERO)

    def stop(self):
        self.drive(0, 0)

    def brake(self):
        if self.sleep is not None:
            self.sleep.value(1)
        self._apply(self.left, 0, True)
        self._apply(self.right, 0, True)

    def disable(self):
        """Outputs off and driver asleep (lowest power, motors coast)."""
        self.left.write(0, 0)
        self.right.write(0, 0)
        if self.sleep is not None:
            self.sleep.value(0)
