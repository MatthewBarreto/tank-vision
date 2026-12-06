# tank-control

Drive code for the two-tank project. The Raspberry Pi decides where to go
(autonomy or a phone joystick), and a Raspberry Pi Pico turns that into PWM for
a DRV8833 driving two TT motors.

```
Phone browser ──Wi-Fi──┐
                       ▼
Pi camera → tank_vision → autonomy ─┐
                                    ├─ mode manager (MANUAL / AUTO / STOP)
phone joystick ─────────────────────┘        │
                                   differential drive (mix, trims, limits)
                                             │  USB serial, "M <left> <right>" at 20 Hz
                                             ▼
                              Pico (MicroPython): timeout, ramp, PWM
                                             │
                                  DRV8833 → left / right TT motors
```

**First time? Follow [FIRST_RUN.md](FIRST_RUN.md) step by step.**

**Status: nothing here has run on the real hardware yet.** What is verified:
the logic tests (`tank-control/tests`), the AI in a 2-D simulator (`sim/`), the Pico firmware run on a PC with a
fake `machine` module (commands, ramp, `TIMEOUT` stop, brake, bad-line `ERR`),
vision → autonomy → wheel commands on synthetic frames, and
`run_tank.py --dry-run` driven over the phone API. Pins, PWM frequency,
`MIN_DUTY`, motor directions and all gains are proposed defaults to check on the bench.

## Layout

| Path | What it does |
|---|---|
| `pico/main.py` | Pico entry point: reads serial commands, ramps, stops on timeout |
| `pico/motor_driver.py` | DRV8833 PWM/direction (truth table below) |
| `pico/safety.py` | Command watchdog and slew (ramp) limiter |
| `pico/protocol.py` | Serial line protocol, shared by Pi and Pico |
| `pico/turret.py` | Optional FS90 pan/tilt servos (off by default) |
| `pico/config.py` | **Pins, inversion, min duty, timeouts: edit this** |
| `raspberry_pi/differential_drive.py` | forward/turn (or ROS Twist) → left/right |
| `raspberry_pi/serial_bridge.py` | Sends commands to the Pico, reads replies |
| `raspberry_pi/autonomy.py` | The AI: roam, avoid walls, search, chase, fire (see "AUTO: the AI" below) |
| `raspberry_pi/obstacles.py` | Camera-only wall sensing (free floor ahead) and stuck detection |
| `raspberry_pi/arena_memory.py` | Adaptive memory: where the enemy was seen, where we got stuck |
| `raspberry_pi/turret_aim.py` | AI aims the pan servo when the camera is on the turret; hull follows |
| `sim/arena_sim.py` | 2-D arena simulator to test the AI without the robot (`--turret` for the servo turret) |
| `sim/replay/` | Animated replay page of simulated matches (`sim/export_replay.py` makes `data.json`) |
| `check_floor.py` | Live check of the wall sensing on the Pi (no motors) |
| `raspberry_pi/mode_manager.py` | Who drives: phone, autonomy, or nobody |
| `raspberry_pi/phone_server.py` + `web/` | Phone controller app (served by the Pi) |
| `raspberry_pi/settings_store.py` | Saves settings changed in the app |
| `raspberry_pi/vision_worker.py` | Runs `tank_vision` on a background thread |
| `run_tank.py` | Starts everything on the Pi |
| `systemd/tank.service` | Optional: start on boot |
| `tests/` | Logic tests (no hardware needed) |

## Wiring (per tank, proposed)

| Pico | DRV8833 | Notes |
|---|---|---|
| GP2 | AIN1 | left motor |
| GP3 | AIN2 | left motor |
| GP4 | BIN1 | right motor |
| GP5 | BIN2 | right motor |
| GP6 | nSLEEP / SLP | HIGH = enabled (set `SLEEP_PIN = None` if your board ties it high) |
| GND | GND | **common ground with the motor battery** |
| GP14 / GP15 | — | pan / tilt servo signal (optional) |

AOUT1/AOUT2 → left TT motor, BOUT1/BOUT2 → right TT motor, VM → motor battery.
The DRV8833 VM range is 2.7–10.8 V and TT motors are usually rated 3–6 V, so
lower `MAX_DUTY` if the battery is higher. Do not power motors or servos from
the Pico's 3V3 pin or the Pi's 5 V pin; give servos their own 5 V supply that
shares ground. The Pico is powered by the Pi over the same USB cable that carries commands.

| IN1 | IN2 | Motor |
|---|---|---|
| PWM | LOW | forward |
| LOW | PWM | reverse |
| LOW | LOW | coast (stop) |
| HIGH | HIGH | brake |

## Pico setup

1. Flash MicroPython for the Pico (hold BOOTSEL, plug in, drop the `.uf2` on the drive).
2. Copy the firmware:
   ```
   pip install mpremote
   cd tank-control/pico
   mpremote cp config.py protocol.py safety.py motor_driver.py turret.py main.py :
   mpremote reset
   ```
3. Bench test with the tank **lifted off the table**. From the Pi:
   `python3 -m serial.tools.miniterm /dev/ttyACM0 115200`, then type
   `M 400 400` (both tracks forward for half a second, then the timeout stops them), `P`, `S`.
   If a track spins backwards, flip `LEFT_INVERT` / `RIGHT_INVERT` in `config.py`.
   Raise `MIN_DUTY` until `M 1 1` just moves the tank on the floor.
   (`mpremote` alone opens the REPL; Ctrl-C stops `main.py`, Ctrl-D restarts it.)

Serial protocol, one line each: `M <left> <right>` (−1000..1000), `S` stop,
`B` brake, `T <pan> <tilt>` (degrees), `P` ping → `PONG <l> <r> <timeouts>`.
The Pico stops the motors by itself if no command arrives for 500 ms.

## Pi setup and running

```
sudo apt install python3-serial
cd ~/tank-vision && git pull
python3 tank-control/run_tank.py --dry-run --no-camera   # try it with no Pico
python3 tank-control/run_tank.py                          # Pico + camera, starts in STOP
python3 tank-control/run_tank.py --mode auto              # drive itself, no phone needed
```

## Phone controller app

`run_tank.py` serves the controller from the Pi, so there is nothing to install
from an app store. Put the phone and the Pi on the same Wi-Fi (or join the Pi
to the phone's hotspot), find the Pi's address with `hostname -I`, and open
`http://<that-address>:8080` in the phone's browser. To get an app icon:
Android Chrome menu ⋮ → "Add to Home screen"; iPhone Safari share button →
"Add to Home Screen". Run with `--key 1234` and open
`http://<address>:8080/?key=1234` once so nobody else on the network can drive it
(the phone remembers the key).

The screen works like a game pad, Wentworth-themed (gold and black, leopard splash screen). It only works sideways; holding the phone upright shows "Turn your phone sideways". On Android the first tap also goes full screen and locks landscape.

- **Health bars**: YOU and ENEMY, both red, 7 hits each (`--health` changes it).
- **D-pad** (left): ▲ forward, ▼ back, ◀ ▶ spin in place; ▲ + ▶ is a gentle arc.
- **Analog stick** (right): drag to drive, push further to go faster. **Tap the middle of the stick to FIRE**, like pressing a stick down on a game pad.
- **FIRE** (stick centre): hit scan. The shot hits only if the camera has a confirmed target
  under the crosshair at that moment (the crosshair turns red and says LOCKED);
  otherwise it is a miss. The ring around the stick's centre shows the 1 s reload (`--reload`).
- **AUTO-FIRE**: when on, the tank fires by itself whenever it is locked, so you
  just drive the crosshair onto the enemy. In AUTO the AI pulls the trigger
  itself when the enemy is *near* the crosshair, so its shots can hit or miss.
- **AI ON/OFF** switch at the top: ON = AUTO mode, the tank drives, aims and
  shoots by itself; OFF = you drive. Touching the D-pad or stick turns AI off and
  gives you control. **STOP** always stops; driving again or turning AI on leaves it.
- At 0 health the tank is **destroyed**: motors lock until REMATCH. At 0 enemy
  health you get **VICTORY**.
- **⚙** opens the Track test (each track on its own, timed 1 s moves) and Drive
  settings (speed cap, turning, per-track power, dead zone, flip/swap tracks).
  Everything is a percentage of full power, so no wheel or track size is needed.
  Settings are saved to `tank-control/settings.json` on the Pi (not in git).
- Laptop: W A S D or arrows drive, F or Enter fires, space = STOP.
- **Logo**: the splash screen and home-screen icon use the Wentworth logo (`web/logo.png`, `web/logo-512.png`); `web/leopard.svg` is shown if logo.png is missing.

**Two tanks:** start each with `--peer http://<other-pi>:8080`. Each hit we
land is sent to the other tank so its own YOU bar drops, and REMATCH resets both.
Without `--peer`, the ENEMY bar still counts your hits.

Try it with no robot at all: `python3 tank-control/run_tank.py --dry-run --no-camera --practice`
(`--practice` makes every shot count as locked so you can see hits and the health bars),
then open `http://<pi-address>:8080` (or `http://localhost:8080` on the Pi itself).

`--require-phone` makes AUTO stop if the phone page is closed (dead-man switch).

To start on boot, see `systemd/tank.service`. Trims and autonomy timings can be
set in the app, or in `tank-control/settings.json` (see `settings.example.json`).

## AUTO: the AI

AUTO (the app's AI ON switch) is a state machine that adapts during the match. No
trained model: it works on the first run and every number can be tuned.

| State | What the tank does |
|---|---|
| SEARCH | Spins in short bursts, pausing so the camera gets sharp frames. Starts toward where the enemy was last seen. After a full turn it picks a new direction (away from walls it hit and from where it just drove) and goes to ROAM. |
| ROAM | Drives forward slowly, steering toward the side with more open floor. Searches again after `roam_s`. |
| AVOID | Floor ahead is blocked: turns toward the open side until the way is clear. |
| ESCAPE | Driving but the picture is not changing (pushing a wall): backs up, turns ~100°, and remembers that direction as blocked. |
| TRACK | Enemy confirmed: steers onto it and keeps distance (never drives forward into a blocked path). **Fires when the enemy is within `fire_aim_x` of the crosshair.** game.py scores a HIT only if the target is really under the crosshair, otherwise a MISS ("AI shot missed"). |
| HOLD / WAIT | Enemy just lost: wait a moment. No camera frames: stand still. |

**Sensors: the camera is the only one.** Walls are found by `obstacles.py`: it
samples the floor colour right in front of the tank and measures how far up the
picture that floor continues on the left, centre and right. "Stuck" is the
picture not changing while driving forward. Weak spots: walls the same colour as
the floor, strong shadows/reflections, things beside the tank (outside the camera
view), and anything behind it when ESCAPE backs up (it reverses blind for 1 s). A cheap HC-SR04 ultrasonic sensor on the Pico would make wall
avoidance much more reliable; the AI takes any `ObstacleReport`, so one can be
added later without changing the state machine.

**Adaptive memory** (`arena_memory.py`): heading is estimated from the turn
commands (no compass), so the memory fades over time. Set `turn_rate_dps` to
the real turn speed (see FIRST_RUN step 11) or the memory points the wrong way.
`"adaptive": false` turns it off.

**Tuning**: all AI numbers are in `settings.json` under `"autonomy"` (wall sensing under `"obstacles"`) (see
`settings.example.json` for every field and its default). Main ones:
`roam_speed`, `block_free` / `clear_free` (how cautious near walls),
`stuck_motion`, `fire_aim_x` (smaller = fewer, more accurate shots),
`turn_rate_dps`.

**Turret (micro servo, pan only)**: if the camera is mounted on the turret,
set `"turret": {"enabled": true}` in `settings.json` and `TURRET_ENABLED = True`
in `pico/config.py`. In AUTO the turret then swings onto the enemy (at most
2° per tick so the tracker keeps the target), the hull turns to bring the
turret back to centre, and the turret recentres 1 s after the enemy is lost.
Wall sensing pauses while the turret is turned away from straight ahead. In
DRIVE the turret stays centred. If it swings the wrong way, set `"pan_invert": true`.
In the simulator the turret version scores about the same as hull-only aiming
(hits in 95–100 % of matches) and bumps into walls less.

**Simulator**: `python3 tank-control/sim/arena_sim.py --compare --png match.png`
runs 20 matches in a made-up 2.4 m arena with boxes and a wandering enemy, using
the real AI, tracking and game code with a faked camera and perfect motors.
Typical result: a hit in 95–100 % of matches, median first hit 10–27 s, about
67–77 % of shots hit, no long stucks. That shows the logic works; it does not
show the real camera sees walls that cleanly or the real tank turns at the
assumed speed. `sim/sample_match.png` is one match (green = AI, red = enemy).

## ROS 2 later

`differential_drive.twist_to_wheels()` takes `geometry_msgs/Twist` values
(`linear.x`, `angular.z`, ROS sign convention). A ROS 2 node can subscribe to
`/cmd_vel`, call it, and pass the result to `SerialBridge.send_motors()`; the
Pico firmware does not change.
