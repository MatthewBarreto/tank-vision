"""Line protocol between the Raspberry Pi and the Pico (USB serial, ASCII).

Pi -> Pico, one command per line ending in "\n":
    M <left> <right>   drive; each -1000..1000 (+ = forward)
    S                  stop (coast or brake per config), clears targets
    B                  brake now
    T <pan> <tilt>     turret servo angles in degrees (0..180)
    P                  ping; Pico answers "PONG <left> <right> <timeouts>"

Pico -> Pi:
    READY tank-pico <version>   on boot
    PONG <left> <right> <timeouts>
    ERR <reason>                bad command (the Pico keeps running)
    TIMEOUT                     command watchdog stopped the motors

Pure Python so it runs on the Pico (MicroPython) and in the PC tests.
"""

VERSION = "0.1"
CMD_MAX = 1000


def _int(token, lo, hi, name):
    try:
        v = int(token)
    except ValueError:
        raise ValueError("bad " + name)
    if v < lo or v > hi:
        raise ValueError(name + " out of range")
    return v


def parse(line):
    """Return (kind, args). Raises ValueError with a short reason on bad input."""
    parts = line.strip().split()
    if not parts:
        raise ValueError("empty")
    kind = parts[0].upper()
    args = parts[1:]
    if kind == "M":
        if len(args) != 2:
            raise ValueError("M needs 2 args")
        return kind, (_int(args[0], -CMD_MAX, CMD_MAX, "left"),
                      _int(args[1], -CMD_MAX, CMD_MAX, "right"))
    if kind == "T":
        if len(args) != 2:
            raise ValueError("T needs 2 args")
        return kind, (_int(args[0], 0, 180, "pan"), _int(args[1], 0, 180, "tilt"))
    if kind in ("S", "B", "P"):
        if args:
            raise ValueError(kind + " takes no args")
        return kind, ()
    raise ValueError("unknown command")


def encode_motor(left, right):
    """Pi side helper; clamps so a bug upstream can never send out-of-range values."""
    left = max(-CMD_MAX, min(CMD_MAX, int(round(left))))
    right = max(-CMD_MAX, min(CMD_MAX, int(round(right))))
    return "M %d %d\n" % (left, right)
