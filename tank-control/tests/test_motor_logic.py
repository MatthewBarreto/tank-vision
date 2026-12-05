"""Logic tests for the tank drive. No Pico, motors, camera or pyserial needed."""
import json
import urllib.error
import urllib.request
from dataclasses import dataclass

import pytest

from pico import protocol
from pico.motor_driver import DUTY_FULL, channel_duties
from pico.safety import CommandWatchdog, SlewLimiter
from pico.turret import angle_to_duty_u16
from raspberry_pi.autonomy import HOLD, SEARCH, TRACK, WAIT, Autonomy, AutonomyConfig
from raspberry_pi.differential_drive import DifferentialDrive, DriveConfig, mix, twist_to_wheels
from raspberry_pi.mode_manager import AUTO, MANUAL, STOP, TEST, ModeManager
from raspberry_pi.phone_server import make_server, serve_in_background
from raspberry_pi.serial_bridge import DryRunBridge
from raspberry_pi.settings_store import SettingsStore


# ---------- DRV8833 truth table ----------

def test_forward_is_pwm_low():
    assert channel_duties(1000) == (DUTY_FULL, 0)
    in1, in2 = channel_duties(500)
    assert in1 > 0 and in2 == 0


def test_reverse_is_low_pwm():
    in1, in2 = channel_duties(-500)
    assert in1 == 0 and in2 > 0


def test_zero_coasts_or_brakes():
    assert channel_duties(0) == (0, 0)
    assert channel_duties(0, brake_on_zero=True) == (DUTY_FULL, DUTY_FULL)


def test_invert_swaps_direction():
    assert channel_duties(400, invert=True) == channel_duties(-400)


def test_min_duty_lifts_small_commands_and_clamps():
    assert channel_duties(1, min_duty=20000)[0] >= 20000
    assert channel_duties(5000) == (DUTY_FULL, 0)          # out of range clamps
    assert channel_duties(1000, max_duty=40000) == (40000, 0)


# ---------- protocol ----------

def test_parse_valid_commands():
    assert protocol.parse("M 300 -200\n") == ("M", (300, -200))
    assert protocol.parse("s") == ("S", ())
    assert protocol.parse("T 90 100") == ("T", (90, 100))
    assert protocol.parse("P") == ("P", ())


@pytest.mark.parametrize("bad", ["", "M 1", "M 1001 0", "M a b", "X", "S 1", "T 200 90"])
def test_parse_rejects_bad_lines(bad):
    with pytest.raises(ValueError):
        protocol.parse(bad)


def test_encode_round_trips_and_clamps():
    assert protocol.parse(protocol.encode_motor(250.4, -999.6)) == ("M", (250, -1000))
    assert protocol.encode_motor(5000, -5000) == "M 1000 -1000\n"


# ---------- safety ----------

def test_watchdog_starts_expired_and_trips_once():
    w = CommandWatchdog(500)
    assert w.expired(0)
    w.feed(1000)
    assert not w.expired(1400)
    assert not w.check(1400)
    assert w.check(1600) and w.timeouts == 1
    assert not w.check(1700)        # reported only once
    w.feed(1800)
    assert not w.expired(1900)


def test_watchdog_uses_tick_diff():
    # Simulate MicroPython ticks wrap with a custom diff.
    period = 1 << 30
    diff = lambda a, b: ((a - b + period // 2) % period) - period // 2  # noqa: E731
    w = CommandWatchdog(500, diff=diff)
    w.feed(period - 100)
    assert not w.expired(200)       # 300 ms later, across the wrap
    assert w.expired(600)


def test_slew_limits_rate():
    s = SlewLimiter(4000)           # 40 units per 10 ms
    assert s.step(0, 1000, 10) == 40
    assert s.step(0, -1000, 10) == -40
    assert s.step(990, 1000, 10) == 1000
    assert s.step(5, 1000, 0) == 5


def test_servo_pulse_widths():
    # 50 Hz -> 20 ms period. 500 us = 2.5 %, 2400 us = 12 %.
    assert angle_to_duty_u16(0) == round(500 / 20000 * 65535)
    assert angle_to_duty_u16(180) == round(2400 / 20000 * 65535)
    assert angle_to_duty_u16(0, limits=(20, 160)) == angle_to_duty_u16(20)


# ---------- differential drive ----------

def test_mix_basic_directions():
    assert mix(1, 0) == (1, 1)
    assert mix(-1, 0) == (-1, -1)
    assert mix(0, 1) == (1, -1)       # +turn = right: left forward, right back
    left, right = mix(1, 0.5)          # desaturated, keeps the ratio
    assert left == 1 and right == pytest.approx(1 / 3)


def test_twist_uses_ros_sign():
    left, right = twist_to_wheels(0.0, 1.0, track_width_m=0.2, max_wheel_mps=0.5)
    assert left < 0 < right           # +angular.z = counter-clockwise = left turn
    assert twist_to_wheels(0.5, 0, 0.2, 0.5) == (1, 1)
    with pytest.raises(ValueError):
        twist_to_wheels(0, 0, 0, 1)


def test_drive_command_scaling_trim_and_deadband():
    d = DifferentialDrive(DriveConfig(max_speed=0.5, turn_scale=1.0, left_trim=0.9))
    assert d.command(1, 0) == (450, 500)
    assert d.command(1, 0, speed_scale=0.5) == (225, 250)
    assert d.command(0.02, 0) == (0, 0)
    with pytest.raises(ValueError):
        DriveConfig(max_speed=2)


# ---------- mode manager ----------

def test_stop_wins_and_is_latched():
    m = ModeManager(start_mode=STOP)
    m.joystick(1, 0, now=0)
    assert m.decide(0.1, 1, 0, "x").forward == 0
    m.set_mode(MANUAL, now=1)
    assert m.decide(1.1, 0, 0, "").forward == 0     # no stale stick carried over
    m.joystick(0.8, 0.1, now=1.2)
    assert m.decide(1.3, 0, 0, "").forward == pytest.approx(0.8)


def test_manual_times_out():
    m = ModeManager(start_mode=MANUAL, manual_timeout_s=0.5)
    m.joystick(1, 0, now=10)
    assert m.decide(10.4, 0, 0, "").forward == 1
    d = m.decide(10.6, 0, 0, "")
    assert d.forward == 0 and d.reason == "no joystick input"


def test_auto_runs_without_phone_unless_dead_man():
    free = ModeManager(start_mode=AUTO)
    assert free.decide(100, 0.3, 0.1, "following target").forward == 0.3
    strict = ModeManager(start_mode=AUTO, require_phone_in_auto=True, phone_link_timeout_s=2)
    assert strict.decide(100, 0.3, 0, "").forward == 0
    strict.heartbeat(99)
    assert strict.decide(100, 0.3, 0, "").forward == 0.3
    assert strict.decide(102, 0.3, 0, "").forward == 0


def test_bad_mode_rejected():
    with pytest.raises(ValueError):
        ModeManager().set_mode("turbo", 0)


# ---------- autonomy ----------

@dataclass
class FakeFollow:
    turn: float
    forward: float
    mode: str
    aim_x: float = None


def test_autonomy_waits_for_fresh_vision():
    a = Autonomy()
    assert a.update(0, None, None)[2] == WAIT
    assert a.update(0, FakeFollow(0.5, 0.5, "tracking", 0.4), vision_age_s=2.0)[2] == WAIT


def test_autonomy_tracks_then_holds_then_searches_toward_last_side():
    cfg = AutonomyConfig(lost_grace_s=1.0, search_turn=0.4, search_burst_s=0.3, search_pause_s=0.3)
    a = Autonomy(cfg)
    f, t, s, _ = a.update(0.0, FakeFollow(-0.3, 0.2, "tracking", aim_x=-0.5), 0.05)
    assert (f, t, s) == (0.2, -0.3, TRACK)
    assert a.update(0.1, FakeFollow(0, 0, "holding"), 0.05)[2] == HOLD
    assert a.update(0.5, FakeFollow(0, 0, "stopped"), 0.05)[2] == HOLD
    f, t, s, _ = a.update(1.2, FakeFollow(0, 0, "stopped"), 0.05)   # search starts here
    assert s == SEARCH and f == 0 and t == pytest.approx(-0.4)       # target was last on the left
    f, t, s, _ = a.update(1.2 + 0.45, FakeFollow(0, 0, "stopped"), 0.05)
    assert s == SEARCH and t == 0                                     # pause to look
    assert a.update(2.0, FakeFollow(0.1, 0.3, "tracking", 0.1), 0.05)[2] == TRACK


def test_search_reverses_after_sweep():
    cfg = AutonomyConfig(lost_grace_s=0, search_burst_s=0.1, search_pause_s=0.1, search_flip_after=3)
    a = Autonomy(cfg)
    stopped = FakeFollow(0, 0, "stopped")
    a.update(0.0, stopped, 0.01)
    first = a.update(0.01, stopped, 0.01)[1]
    later = a.update(0.61, stopped, 0.01)[1]
    assert first > 0 and later < 0


# ---------- phone server ----------

def _call(port, path, body=None, key=None):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}",
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", **({"X-Tank-Key": key} if key else {})})
    with urllib.request.urlopen(req, timeout=2) as r:
        return r.status, r.read()


def test_phone_server_drives_and_switches_mode():
    clock = [50.0]
    modes = ModeManager(start_mode=STOP)
    server = make_server(modes, lambda: {"mode": modes.mode}, host="127.0.0.1", port=0,
                         key="k1", clock=lambda: clock[0])
    serve_in_background(server)
    port = server.server_address[1]
    try:
        status, page = _call(port, "/")
        assert status == 200 and b"Tank controller" in page
        with pytest.raises(urllib.error.HTTPError) as e:
            _call(port, "/api/mode", {"mode": "manual"})        # no key
        assert e.value.code == 403
        _call(port, "/api/mode", {"mode": "manual"}, key="k1")
        _call(port, "/api/drive", {"forward": 0.7, "turn": -0.2, "speed": 0.5}, key="k1")
        d = modes.decide(50.1, 0, 0, "")
        assert (d.forward, d.turn, d.speed_scale) == (0.7, -0.2, 0.5)
        with pytest.raises(urllib.error.HTTPError) as e:
            _call(port, "/api/mode", {"mode": "warp"}, key="k1")
        assert e.value.code == 400
    finally:
        server.shutdown()
        server.server_close()


def test_dry_run_bridge_records():
    b = DryRunBridge(log=lambda *_: None)
    b.send_motors(100, -100)
    b.stop()
    assert list(b.sent) == [(100, -100), (0, 0)]


# ---------- test mode, live settings ----------

def test_raw_command_skips_mixing_but_keeps_caps():
    d = DifferentialDrive(DriveConfig(max_speed=0.5))
    assert d.raw_command(1, -0.5) == (500, -250)
    assert d.raw_command(1, 1, speed_scale=0.5) == (250, 250)


def test_invert_and_swap_fix_wiring_without_reflashing():
    base = DriveConfig(max_speed=1, turn_scale=1)
    assert DifferentialDrive(base.updated({"left_invert": True})).command(1, 0) == (-1000, 1000)
    assert DifferentialDrive(base.updated({"right_invert": True})).raw_command(0.5, 0.5) == (500, -500)
    assert DifferentialDrive(base.updated({"swap_sides": True})).raw_command(1, 0.2) == (200, 1000)


def test_settings_validation():
    c = DriveConfig()
    with pytest.raises(ValueError):
        c.updated({"cmd_max": 5})
    with pytest.raises(ValueError):
        c.updated({"max_speed": 3})
    with pytest.raises(ValueError):
        c.updated({"left_invert": "yes"})
    with pytest.raises(ValueError):
        c.updated({"max_speed": True})


def test_test_mode_uses_sliders_and_times_out():
    m = ModeManager(start_mode=TEST, manual_timeout_s=0.5)
    assert m.decide(0, 0, 0, "").wheels == (0, 0)
    m.raw(0.4, -0.3, now=1)
    d = m.decide(1.2, 0.9, 0.9, "auto ignored")
    assert d.wheels == (0.4, -0.3) and d.source == TEST
    assert m.decide(1.6, 0, 0, "").wheels == (0, 0)
    m.set_mode(MANUAL, now=2)
    assert m.decide(2.1, 0, 0, "").wheels is None


def test_settings_store_saves_and_keeps_autonomy(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text(json.dumps({"autonomy": {"search_turn": 0.3}}))
    drive = DifferentialDrive()
    store = SettingsStore(drive, path, log=lambda *_: None)
    out = store.set({"max_speed": 0.4, "right_invert": True})
    assert out["max_speed"] == 0.4 and drive.cfg.right_invert
    saved = json.loads(path.read_text())
    assert saved["autonomy"] == {"search_turn": 0.3}
    assert DriveConfig(**saved["drive"]) == drive.cfg
    with pytest.raises(ValueError):
        store.set({"max_speed": 9})
    assert drive.cfg.max_speed == 0.4            # bad change leaves the old settings


def test_phone_server_test_mode_settings_and_app_files(tmp_path):
    modes = ModeManager(start_mode=STOP)
    drive = DifferentialDrive()
    store = SettingsStore(drive, tmp_path / "s.json", log=lambda *_: None)
    server = make_server(modes, lambda: {"mode": modes.mode}, host="127.0.0.1", port=0,
                         clock=lambda: 10.0, settings=store)
    serve_in_background(server)
    port = server.server_address[1]
    try:
        assert b"Tank" in _call(port, "/manifest.webmanifest")[1]
        assert b"<svg" in _call(port, "/icon.svg")[1]
        _call(port, "/api/mode", {"mode": "test"})
        _call(port, "/api/raw", {"left": 0.5, "right": -0.5, "speed": 1})
        assert modes.decide(10.1, 0, 0, "").wheels == (0.5, -0.5)
        _, body = _call(port, "/api/settings", {"left_invert": True})
        assert json.loads(body)["left_invert"] is True and drive.cfg.left_invert
        assert json.loads(_call(port, "/api/settings")[1])["left_invert"] is True
        with pytest.raises(urllib.error.HTTPError) as e:
            _call(port, "/api/settings", {"bogus": 1})
        assert e.value.code == 400
    finally:
        server.shutdown()
        server.server_close()
