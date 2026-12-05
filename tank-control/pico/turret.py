"""Optional pan/tilt servos (FS90 class, 50 Hz). Off unless TURRET_ENABLED."""

SERVO_FREQ = 50


def angle_to_duty_u16(angle, min_us=500, max_us=2400, freq=SERVO_FREQ, limits=(0, 180)):
    angle = max(limits[0], min(limits[1], angle))
    pulse_us = min_us + (max_us - min_us) * angle / 180.0
    period_us = 1000000.0 / freq
    return int(pulse_us / period_us * 65535 + 0.5)


class Turret:
    def __init__(self, cfg):
        from machine import Pin, PWM
        self.cfg = cfg
        self.pan = PWM(Pin(cfg.PAN_PIN))
        self.tilt = PWM(Pin(cfg.TILT_PIN))
        self.pan.freq(SERVO_FREQ)
        self.tilt.freq(SERVO_FREQ)
        self.point(90, 90)

    def point(self, pan_deg, tilt_deg):
        c = self.cfg
        self.pan.duty_u16(angle_to_duty_u16(pan_deg, c.SERVO_MIN_US, c.SERVO_MAX_US, limits=c.PAN_LIMITS))
        self.tilt.duty_u16(angle_to_duty_u16(tilt_deg, c.SERVO_MIN_US, c.SERVO_MAX_US, limits=c.TILT_LIMITS))
