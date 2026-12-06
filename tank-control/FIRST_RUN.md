# First run checklist

Work through this in order. Each step catches a problem before the next one can
make it worse. Keep the tank **lifted off the table** until step 6.

## Before the robot day (no motors needed)

1. **Pi software**
   ```
   cd ~/tank-vision && git checkout main && git pull
   sudo apt install python3-serial
   pip install mpremote        # or: pipx install mpremote
   ```
2. **Try the phone app with no robot**
   ```
   python3 tank-control/run_tank.py --dry-run --no-camera --practice
   ```
   On the phone (same Wi-Fi), open `http://<pi-address>:8080`; `hostname -I` shows the address.
   Press the D-pad and the stick: the track % should change. Turn the phone sideways. Tap the middle of the stick to fire: the ENEMY bar drops (practice mode). Add the page to the home screen.
3. **Flash the Pico** (only USB to the Pi, nothing else connected)
   - Hold BOOTSEL, plug in, drag the MicroPython `.uf2` for the Pico onto the drive.
   - Copy the code:
     ```
     cd ~/tank-vision/tank-control/pico
     mpremote cp config.py protocol.py safety.py motor_driver.py turret.py main.py :
     mpremote reset
     ```
   - Check it answers: `python3 -m serial.tools.miniterm /dev/ttyACM0 115200`, type `P` + Enter.
     Expect `PONG 0 0 0`. Ctrl-] quits. The onboard LED blinks slowly while it waits.
4. **Set the buck converters with a multimeter, before connecting anything to them**
   - Motor buck: about **6.0 V** → DRV8833 VM.
   - Pi buck: **5.1 V**, rated 3 A or more → Pi 5 V.

## On the robot day

5. **Wiring, power off** (see the table in README.md)
   - GP2 → AIN1, GP3 → AIN2 (left motor), GP4 → BIN1, GP5 → BIN2 (right motor), GP6 → nSLEEP.
   - AOUT1/AOUT2 → left motor, BOUT1/BOUT2 → right motor.
   - **All grounds together**: battery minus, both bucks, DRV8833 GND, Pico GND, Pi GND.
   - Pico ↔ Pi by USB. Double-check the battery polarity before plugging it in.
6. **Power up, tank still lifted.** Start the real thing:
   ```
   python3 tank-control/run_tank.py --no-camera
   ```
   The log should say `PICO LINK open on /dev/ttyACM0` and the app should show `pico ok`.
7. **Track test** (⚙ → Track test)
   - Push the LEFT slider up: the left track should roll forward. Same for RIGHT.
   - Backwards? Settings → Flip left/right track. Wrong side moves? Settings → Swap sides.
   - Use "Forward 1 s" and "Spin left 1 s" to confirm.
8. **Lowest moving power, tank on the floor.** Drag a slider up slowly and note the % where the
   track just starts moving. If it needs more than about 40 %, raise `MIN_DUTY` in
   `pico/config.py` (e.g. 22000 → 28000), copy `config.py` to the Pico again and reset it.
9. **Drive.** Tap DRIVE, start with the speed slider at 30–50 %. If it drifts when going straight,
   lower that side's track power in Settings. Too twitchy turning → lower Turning sensitivity.
10. **Autonomy.** Restart with the camera:
    ```
    python3 tank-control/run_tank.py --vision-config config/red_cup.json
    ```
    Put the red cup in view: the crosshair should turn red (LOCKED) when it is centred, and tapping the middle of the stick should hit. Then turn AI ON. It should turn toward the cup, drive to it and fire (some shots may miss);
    take the cup away and it should hold still, search by turning in place, then drive off to explore. STOP at any time.
11. **Tune the AI for the arena** (keep a hand near STOP)
    - **Wall sensing:** stop `run_tank.py`, then `python3 tank-control/check_floor.py --save /tmp/floor.jpg`.
      Put the tank in open floor: L/C/R should be near 1.00. Move it toward a wall: C should drop below 0.30 about
      15–20 cm before the wall. Open `/tmp/floor.jpg` over VNC: green should cover the floor and stop at walls.
      Floor patterned or tape lines counted as walls → raise `--tol` (e.g. 25). Walls missed → lower it (e.g. 12).
      `motion` should be below 1.5 with the tank still, and higher when you push it by hand.
    - **Turn speed:** in DRIVE, at your usual speed slider, hold full right on the D-pad for 4 s and estimate the
      degrees turned. `turn_rate_dps` = degrees ÷ 4 (e.g. 360° in 4 s → 90).
    - Put what you found in `tank-control/settings.json`: `turn_rate_dps` under `"autonomy"`, and a changed
      `--tol` / `--horizon` as `"obstacles": {"color_tol": 25, "horizon_frac": 0.45}`. Then try AUTO in the arena. Too timid near walls → lower
      `block_free`; bumps into walls → raise it or lower `roam_speed`.
12. **Turret (only if the camera is on the pan servo)**
    - Servo signal → GP14, servo power from the 5 V buck (not the Pico's 3V3), grounds together.
    - In `pico/config.py` set `TURRET_ENABLED = True`, copy it to the Pico and reset it.
    - In `tank-control/settings.json` add `"turret": {"enabled": true}` and restart `run_tank.py`.
    - Turn AI ON with the cup off to one side: the turret should swing toward it. If it swings away,
      add `"pan_invert": true`. If it hits its end stop, narrow `PAN_LIMITS` in `pico/config.py` and
      `"pan_limits"` in settings.json to match.

If something stops working: the Pico stops the motors by itself 0.5 s after the Pi goes quiet,
the terminal running `run_tank.py` shows what it is doing, and `P` in miniterm (with `run_tank.py`
stopped) is the quickest check that the Pico is alive.
