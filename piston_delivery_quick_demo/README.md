# TurtleBot 4 Block Delivery — Quick Demo (continuous motion)

Quick Demo now runs the piston **smoothly and continuously** while it watches the Pixy2, and writes neutral **5780** the instant a full block is confirmed. Setup is reduced to typing two verified numbers. The motor-disabled demo needs no setup at all.

> **Simulation vs. hardware:** `python3 simulation_test.py` ran **91 automated tests, all passed** (see `TEST_RESULTS.txt`). They use a simulated motor, crank, 60 fps camera, blocks and navigation, plus your partner's navigation code over a fake ROS 2 layer. They show the *software logic* behaves as designed. They do **not** show that your motor, crank, Pixy2, ROS 2 network or TurtleBot work. Nothing in this version has run on the robot yet.

---

## 1. Exact commands

Your setup: user `ubuntu`, last known IP `167.96.157.132`, project `~/piston_delivery/piston_delivery`, venv `~/motor_env`, ROS 2 Jazzy, Windows + Ubuntu WSL, transfer by SCP.

### 1.1 Back up the robot copy (WSL terminal on the laptop)
```bash
ssh ubuntu@167.96.157.132 'cp -a ~/piston_delivery ~/piston_delivery_backup_$(date +%Y%m%d_%H%M) && ls ~ | grep piston_delivery'
```

### 1.2 Copy the package to the robot (WSL terminal on the laptop)
Download `piston_delivery_quick_demo.zip` to Windows **Downloads**, then:
```bash
cd "$(wslpath "$(cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')")/Downloads"
unzip -o piston_delivery_quick_demo.zip
cd piston_delivery_quick_demo
scp *.py demo_config.json README.md TEST_RESULTS.txt requirements.txt ubuntu@167.96.157.132:~/piston_delivery/piston_delivery/
```
- **This package's `demo_config.json` is the new format.** If you had already saved settings in the previous Quick Demo, you can leave `demo_config.json` out of the `scp`. Your file is converted automatically: a measured forward motor-on time becomes the forward budget. Step-based values that cannot be converted are cleared, and you're told so.
- `config.json`, `piston_state.json` and `demo_state*.json` are never copied, so your calibration is kept.
- If `unzip` is missing in WSL: `sudo apt install unzip`.

### 1.3 Log in and run the tests (robot)
```bash
ssh ubuntu@167.96.157.132
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 simulation_test.py 2>&1 | tail -3
```
Expect `Ran 91 tests ... OK`. If ROS 2 is sourced in that terminal, the 9 fake-ROS tests are skipped and you'll see `OK (skipped=9)`.

No new packages are needed. Everything uses what was already working: `adafruit_pca9685`, `board`, `busio` and the Pixy2 `pixy` module in motor_env, plus `rclpy` from ROS 2 Jazzy.

### 1.4 Motor-disabled demo (immediately, no settings needed)
No hardware at all (keyboard-simulated camera, you confirm arrivals):
```bash
python3 delivery_controller.py --demo --dry-run --sim-camera --standalone
```
With the real Pixy2 and your partner's navigation. The motor is never energised; slide the blocks by hand while it "unloads". Each simulated run window is 15 s.
```bash
# terminal 1 (navigation)
ssh ubuntu@167.96.157.132
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
python3 trident_navigator.py

# terminal 2 (delivery controller)
ssh ubuntu@167.96.157.132
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 delivery_controller.py --demo --dry-run
```
Every simulated unloading message starts with `[SIMULATED - motor NOT energised]`.

### 1.5 Enable the POWERED demo: enter two verified values (once)
```bash
python3 delivery_controller.py --demo-set forward_budget_s=SECONDS final_eject_s=SECONDS
```
Replace each `SECONDS` with **your verified number**:

| Value | Meaning |
|---|---|
| `forward_budget_s` | Total forward motor-on seconds the crank can safely run from home to its maximum safe extension, at your forward duty |
| `final_eject_s` | Seconds of continuous forward motion, after the last block is recognised, that push it off the platform. Must be 3.0 or less. |

The values are saved permanently in `demo_config.json`. If you haven't measured them yet, time it with the motor test console (1.7) using a stopwatch.

**Optional values:**
```bash
python3 delivery_controller.py --demo-set forward_duty=5600 reverse_duty=6100        # all regions
python3 delivery_controller.py --demo-set profiles.end.forward_duty=DUTY              # one region
python3 delivery_controller.py --demo-set middle_starts_at_s=SECONDS end_starts_at_s=SECONDS
python3 delivery_controller.py --demo-set reverse_budget_s=SECONDS                    # motor_test attached mode
python3 delivery_controller.py --demo-setup                                           # same values, one prompt each
```
Invalid values are refused and nothing is saved:
- a forward duty must be below 5780 and a reverse duty above it
- a duty may not share neutral's register value
- a duty may not be more than 800 from neutral
- `final_eject_s` may not exceed 3.0 s

### 1.6 POWERED Quick Demo
Terminal 1: navigation as in 1.4. Terminal 2:
```bash
ssh ubuntu@167.96.157.132
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 delivery_controller.py --demo
```
Without navigation (you confirm each arrival yourself): `python3 delivery_controller.py --demo --standalone`

Also in the normal menu (`python3 delivery_controller.py`):

| Option | What it does |
|---|---|
| 12 | Powered Quick Demo |
| 13 | Dry run |
| 14 | Settings |
| 15 | Motor test console |

### 1.7 Direct motor test console
```bash
python3 motor_test.py            # real motor
python3 motor_test.py --dry-run  # practice, nothing energised
```
| Command | Meaning |
|---|---|
| `f 5600 1.0` | Forward continuously at 5600 for 1.0 s, then neutral |
| `r 6100 1.0` | Reverse continuously at 6100 for 1.0 s, then neutral |
| `s` | Neutral now |
| `q` | Neutral and exit |
| `mode free` | Linkage disengaged: unrestricted speed testing |
| `mode attached` | Linkage attached: forward and reverse time budgets enforced |
| `home` / `status` / `ack` / `help` | Confirm home, show state, clear a fault after inspection, list commands |

The maximum duration is 3.0 s, and SPACE or `s` stops a movement early. **Use this to retract the piston after a demo**, for example `r 6100 1.0` repeated while you watch, then `home`.

### 1.8 Stopping
- **Piston:** SPACE or `s` during a movement. Ctrl+C anywhere (neutral 5780 is written).
- **Navigation:** Ctrl+C in terminal 1.
- **Everything:**
  1. Ctrl+C the controller.
  2. Ctrl+C the navigator.
  3. **Open the physical motor power cutoff.** The PCA9685 keeps outputting its last value after any program exits.

---

## 2. How the continuous motion works

**Startup:**
1. Motor: 50 Hz, then neutral 5780 on channel 12.
2. Pixy2 opened.
3. Navigation must answer on `/nav_status`. If it doesn't, you're offered terminal navigation.
4. Settings shown.
5. You confirm the piston is at home.
6. Number of blocks (1–3).
7. Type `GO`.
8. The full delivery runs.

**Each piston run:**
- The forward duty is written **once** and the motor keeps running.
- About every 5 ms the program:
  - takes the **newest Pixy2 frame, if one has arrived**, without ever waiting for the camera
  - checks the stop keys and the navigation interlock (robot holding at the right station)
  - checks the time limits
- A block counts only after it passes the full-block geometry checks in **consecutive frames** (unchanged). The moment it counts, **neutral 5780 is written first**, before any message or navigation request.

**Run limits.** A run ends with neutral when any one of these happens:

| Event | Result |
|---|---|
| Block recognised | Normal stop |
| Final ejection time `final_eject_s` reached | Normal stop, then a camera check that the block is gone. If it is still visible, the program faults and asks for manual confirmation. |
| **3.0 s of continuous running** (`MAX_CONTINUOUS_MOTOR_TIME`) | **TIMEOUT fault latched.** Nothing moves until you inspect the crank and type `ACK`. The motor is never restarted automatically. |
| Forward travel budget used up | Fault |
| No new camera frame for 0.5 s | Fault (camera stalled; not treated as an ejection) |
| Camera error, navigation lost, wrong station, unknown signature | Fault |
| SPACE / `s` | Operator stop (fault, needs `ACK`) |
| Ctrl+C or any program error | Neutral, then exit |

**Travel protection is a time budget.** The program adds up forward motor-on time since you last confirmed home. It is never reset by a new station or a new block, only by confirming home. A final ejection run that wouldn't fit in the remaining budget is refused before the motor starts.

**Crank-position duties.** The crank position is an **estimate**: forward motor-on seconds since home (there is no encoder). If you set `middle_starts_at_s` / `end_starts_at_s`, the duty switches to that region's value **while the motor keeps running**, with no stop in between.

**Repeated colours and the last block** work exactly as before. A same-colour next block is unloaded without a trip. A different colour stops the piston and requests the new station. The last block gets the timed ejection run plus the camera check.

**No automatic retraction.** The piston is left extended. Retract it with `motor_test.py`.

**Restart protection.** If the program stopped while the motor was running, the position is marked uncertain and a fault must be acknowledged.

**Register readback is never treated as proof that the motor stopped.** Messages always tell you to look at it. If neutral can't be written or read back, the fault says **DISCONNECT MOTOR POWER NOW**.

### What was removed from Quick Demo
- The calibration menus are not required.
- Step counts and incremental (pulse) movement are gone.
- The stroke and return measurement procedures are gone.

The original calibration program is still available, unchanged (Part 2), for troubleshooting.

### `demo_config.json`
| Key | Initial value | Meaning |
|---|---|---|
| `hardware` | bus 1, 0x40, channel 12, 50 Hz, neutral 5780 | Your confirmed values |
| `profiles.{beginning,middle,end}` | forward 5600, reverse 6100 | Duty per estimated crank region |
| `regions.middle_starts_at_s`, `end_starts_at_s` | none | Region switch points (forward motor-on seconds) |
| `travel.forward_budget_s` | **none** (required, your verified value) | Total forward motor-on time allowed since home |
| `travel.final_eject_s` | **none** (required, at most 3.0) | Last-block ejection run |
| `travel.reverse_budget_s` | none | Optional, for `motor_test.py` attached mode |
| `motion.frame_timeout_s` | 0.5 | Camera-stall stop while moving |
| `motion.dry_run_max_run_s` | 15 | Dry run only (motor never energised) |
| `camera` | red 1, green 2, yellow 3, X, −1 | Your Pixy2 settings |
| `retraction.auto_retract_enabled` | false | Quick Demo never retracts automatically |

Camera thresholds and ROS topics come from your existing `config.json`.

---

## 3. Navigation (your partner's code, unchanged)

`trident_navigator.py` is unchanged and starts with `python3 trident_navigator.py`.

| Destination | Route |
|---|---|
| Red | Existing red route |
| Yellow | Existing yellow route |
| Green | The original **blue** branch moves, distances, turns, speeds and return path |

Topics (`/target_color`, `/nav_status`, `/unload_status`), request IDs, acknowledgements, arrival confirmation, heartbeats and interlocks are unchanged. The navigator never drives while the controller reports the motor active. The piston never runs unless the navigator reports it is holding, stationary, at the right station; this is checked on every loop of a run.

---

## 4. Files
| File | Status |
|---|---|
| `quick_demo.py` | **Rewritten**: continuous runs with nonblocking camera polling, time budget, `--demo-set` |
| `motor_test.py` | Updated: continuous runs, time-budget attached mode |
| `demo_config.json` | Updated format (time budget, duties per region) |
| `delivery_controller.py` | Updated: `--demo-set`, menu text |
| `simulation_test.py` | Updated: 91 tests |
| `motor_controller.py`, `pixy_controller.py`, `navigation_interface.py`, `delivery_protocol.py`, `config_manager.py`, `trident_navigator.py`, `requirements.txt` | Unchanged |
| `README.md`, `TEST_RESULTS.txt` | This file; actual test output |

---

## 5. Before the powered demo
- [ ] Dry run with the real Pixy2 and navigation (`--demo --dry-run`)
- [ ] `forward_budget_s` and `final_eject_s` entered from **verified** observations (1.5)
- [ ] Check that a block becomes fully visible within **3.0 s** of continuous running at your forward duty. If it doesn't, the run will TIMEOUT: use a faster forward duty (further below 5780), or load the blocks closer to the camera.
- [ ] One block powered, then two, then three (R, G, Y and repeated colours)
- [ ] Physical cutoff in your hand for every powered run

---

# PART 2 — Full calibration program reference (version 2, unchanged)

> This part describes the original calibration program (menus 1–11), which is still included. Test counts quoted below refer to that earlier version; the current suite is described in Part 1.

This version makes two changes:

- **Motor control uses raw duty cycles.** The program now writes exactly the duty-cycle values that worked when you typed them into Python by hand, on channel 12.
- **Green is a third block colour.** Its default Pixy2 signature is your trained value 2. Its drop-off station replaces the original blue station, so by default green uses your partner's existing blue branch route exactly.

Everything else (block separation, travel limits, the handshake with navigation, fault handling) works as before.

> **Status:** 59 automated tests pass against simulated hardware (section 9). Nothing in this version has run on your robot. Simulated success does not show that the motor, MC29, Pixy2, ROS 2 links or TurtleBot driving work.

---

## 1. Why the motor did not behave in the old program

These causes come from the code in the previous version that I gave you. I can't see the files or `config.json` currently on your robot. If either was edited by hand, some details may differ.

1. **The old default commands were all "forward" on your hardware.** The old version converted microseconds to register counts using the frequency the library reports (50.0288 Hz):

   | Old setting | Register value | What your MC29 does with it |
   |---|---|---|
   | 1500 µs "neutral" | 4912 (count 307) | Well below your real neutral of 5780 (count 361), and even below your working forward value of 5600 → runs **forward** |
   | 1550 µs "forward" | 5088 | Forward |
   | 1450 µs "reverse" | 4752 | Forward |

   This explains the original symptoms: the motor ran at startup, "neutral" and `q` didn't stop it, and "reverse" didn't reverse. Your MC29 setup only stops at register count 361, which the old code would call about 1762 µs. The µs labels were never trustworthy anyway, because 50.0288 Hz is calculated from the prescaler, not measured.

2. **Changing the channel in the settings menu had no effect until a restart.** The old driver stored `pca.channels[channel]` once, at startup. If the program started with channel 0 and you changed it to 12 in the menu, every command still went to channel 0 until you restarted.

3. **The "opposite direction" fix in the powered response test mirrored the values instead of swapping them.** It computed `neutral − (forward − neutral)`. With your asymmetric values, a forward of 5600 would have become 5960 instead of your tested reverse of 6100. A value that close to neutral may sit in the MC29 dead band, so reverse becomes unreliable.

4. **Jogs lasted only 0.3 s.** Your manual tests ran the motor continuously. A 0.3 s jog at slow speed, with the linkage attached, can produce no visible motion.

5. **Forward and reverse couldn't be edited from the menu,** so they had to be hand-converted and typed into `config.json`. Every conversion step was another chance for error.

Converting your duty values correctly does give the right register counts: 5600 → 1708 µs → count 350, 5780 → 1762.9 µs → count 361, and 6100 → 1860.5 µs → count 381. That is why the converted neutral held the motor still. Causes 2–4 are the most likely reasons forward and reverse still failed.

### What changed

- **No microseconds anywhere.** `config.json` stores `forward_duty`, `neutral_duty` and `reverse_duty`, and the driver writes them with the same calls as your manual test: `busio.I2C(board.SCL, board.SDA)`, `PCA9685(address=0x40)`, `frequency = 50`, `channels[12].duty_cycle = …`.
- **The channel is looked up on every write.** A channel or frequency change first writes neutral on the old channel, then neutral on the new one.
- **"Opposite direction" swaps the two values exactly.**
- **Jogs default to 1.0 s.** Jog length, step, channel, frequency, all three duty values, maximum rotation and maximum movement time can all be edited in menu 4 → 6.
- **Forward may be below neutral.** Validation only requires forward and reverse to sit on opposite sides of neutral, and neither may share neutral's 12-bit register value.
- **Every neutral write is read back.** If the readback doesn't hold neutral, that is a fault telling you to use the physical cutoff. A good readback is reported as "register OK", never as "motor stopped".

### 12-bit quantisation

The PCA9685 keeps `duty >> 4`, so the library reads back `(duty >> 4) << 4`:

| Command | Requested | Register count | Readback |
|---|---|---|---|
| Forward | 5600 | 350 | 5600 |
| Neutral | 5780 | 361 | 5776 |
| Reverse | 6100 | 381 | 6096 |

One register step equals 16 duty units, so the default adjustment step is 16.

---

## 2. Files

| File | Changed in v2? | Purpose |
|---|---|---|
| `delivery_controller.py` | yes | Menu, delivery state machine, lock explanations, migration notice |
| `motor_controller.py` | **rewritten** | Raw-duty driver, calibration, manual control, retraction |
| `pixy_controller.py` | yes | Green colour; each colour learned separately; green check |
| `navigation_interface.py` | yes | Green; fails fast if the navigator has no green route |
| `delivery_protocol.py` | yes | Green added; navigator advertises its available stations |
| `trident_navigator.py` | yes | Green = the existing blue branch route by default (section 6) |
| `config_manager.py` | yes | Schema 3 (duty values; signatures red 1 / green 2 / yellow 3) and automatic migration |
| `simulation_test.py` | yes | 39 arrangements plus duty, driver and migration regression tests |
| `README.md` | yes | This file |
| `requirements.txt` | no | Unchanged; no new dependencies |
| `config.json` | **not shipped** | Your existing file is migrated automatically (section 3) |

---

## 3. Configuration migration (keep your existing config.json)

Don't copy a new `config.json` over yours. The first time the new program loads your file, it saves an untouched copy first. The copy is called `config.json.v1-backup` for the original µs format, or `config.json.v2-backup` if you already ran the previous version of this program.

**If your file is still in the original µs format (schema 1),** the program:

1. saves the backup
2. removes `neutral_us`, `forward_us`, `reverse_us`, `step_us`, `max_offset_from_neutral_us` and `calibration_max_run_s`, so no µs value can override the duty values
3. sets the confirmed motor values: channel 12, 50 Hz, forward 5600, neutral 5780, reverse 6100, step 16
4. keeps the I2C bus and address, `max_extension_deg` (90), navigation topics, red signature 1, yellow signature 3, motion axis X, motion direction −1, and all other camera thresholds
5. sets `green_signature` to **2**, your trained value (see below)
6. clears the motor measurements made with the old commands: speeds, coast, stop latency and ejection angle. It also turns off and un-validates automatic retraction.
7. resets the checklist items those measurements depended on: channel, neutral, forward, reverse, stop, speeds, ejection
8. resets the **PWM waveform** and **battery voltage** items. You've said you had no oscilloscope, logic analyser or multimeter, so earlier "yes" answers can't count as measurements. Re-answer them in menu 1, where you may **waive** them (see section 8).
9. keeps the camera checklist items, I2C, frequency readback, MC29 wiring, common ground and physical cutoff
10. marks the piston position as unverified, so you must confirm home before timed moves

**If you already ran the previous version (schema 2),** only the signatures change. A missing green signature is filled with 2, and a missing red or yellow with 1 or 3. A value you calibrated yourself is **never overwritten**. Your motor calibration and checklist are left untouched.

For a brand-new install, the defaults are already red 1, green 2 and yellow 3.

Preview the migration without saving anything:
```bash
cd ~/piston_delivery/piston_delivery
python3 config_manager.py
```

---

## 4. Green colour

- **Default signature: green = 2**, as trained in PixyMon (red = 1, yellow = 3). No calibration is needed to use it.
- **Recommended live check:** menu 3 → 3 → answer **n** to re-learning, then **y** to the live check. The program confirms that a full green block is accepted and a half-visible one is rejected. The result is recorded as `camera_green_signature`. It isn't required, because the full-visibility geometry check already applies to every colour.
- **Recalibrating:** menu 3 → 1 / 2 / 3 → answer **y** to re-learn. The program refuses a signature that another colour already uses, and never changes the other colours.
- **Unknown signatures:** a block whose signature is not 1, 2 or 3 stops the motor and faults.

## 5. Delivery behaviour (unchanged logic, now three colours)

```
START: camera checks first; piston pushes only if no full block is visible
  → full block seen in 2 consecutive frames → NEUTRAL written first → colour → request station
  → robot drives (piston stopped) → arrives and is stationary → piston pushes
  → next distinct block fully visible → NEUTRAL first
       same colour      → previous block counted (inferred), keep unloading here
       different colour → previous block counted (inferred), request the new station
  last block → push to the calibrated ejection angle → camera must no longer see it
  → optional retraction (only if validated) → you confirm home → robot returns to START
```

**Inferred vs. verified ejection.** There is no ejection sensor. A block is counted as delivered because the next block becomes fully visible (your mechanical assumption). The last block counts as "presumed delivered" when the camera no longer sees it after the ejection movement. If the camera still sees it, the program faults and asks for manual confirmation.

**Safeguards kept.** Partial blocks are rejected. Touching same-colour blocks are separated by a backward jump of the leading edge of at least half a block. A dropout or a change of tracking index never counts as a new block. Two consecutive frames must agree. The cumulative travel limit is enforced. Automatic retraction is refused when the position is uncertain.

---

## 6. Navigation changes (`trident_navigator.py`)

Your partner's routes are red (straight ahead), blue (left branch) and yellow (right branch). **The green station replaces the blue station.** By default, a green request runs the **existing blue branch functions themselves** (`intersection_to_station('blue')` and `station_to_intersection('blue')`), so the moves, distances, turn angles, speeds and return path are identical:

| Leg | Moves (unchanged from the original blue route) |
|---|---|
| Intersection → green | rotate LEFT_90 (+1.5708 rad) → drive 1.0 m → rotate RIGHT_90 (−1.5708 rad) → drive 1.0 m → rotate TURN_180 |
| Green → intersection | drive 1.0 m → rotate LEFT_90 → drive 1.0 m → rotate LEFT_90 |
| Speeds | drive 0.20 m/s, turn 0.45 rad/s |

A test drives both green legs with the movement commands recorded. It checks that the commands are identical to the blue route and to the table above, and that the red and yellow commands are unchanged.

What was added to the file (nothing existing was changed):

- **`green_route` parameter, default `blue_branch`.** No launch option is needed. Other values are only for a future course change:
  - `-p green_route:=none` refuses green requests with a reason.
  - `-p green_route:=custom -p green_steps:="…"` takes `L90` / `R90` / `D<metres>` steps from the intersection, with the 180° turn added automatically.
- **Advertised stations:** every `/nav_status` message carries a `stations` list. With the default setting it is `red, yellow, blue, green`.
- **Test mode:** also accepts `green`, which drives the blue branch.
- **The original blue route is still in the code untouched.** A `blue` request goes to the same physical station as green.
- **Unchanged:** request IDs, acknowledgements, heartbeats, timeouts, the interlock checked before every action, holding at a station until the controller sends the next authorised request, and the `all` test course.

## 7. ROS 2 topics (unchanged names)

| Topic | Direction | Content (std_msgs/String, JSON in delivery mode) |
|---|---|---|
| `/target_color` | controller → navigator | `{"cmd":"goto","req":N,"color":"red|yellow|green|blue"}`, `{"cmd":"return_start","req":N}`, `{"cmd":"cancel","req":N}`; plain `red`/`yellow`/`green`/`blue`/`all` in test mode only |
| `/nav_status` | navigator → controller | `{"state":…,"req":N,"station":…,"stationary":bool,"stations":[…],"detail":…}`. States: `idle`, `ack`, `rejected`, `traveling`, `arrived`, `holding`, `at_start`, `failed`, `cancelled`, `test_mode` |
| `/unload_status` | controller → navigator | `{"state":…,"next_req":N,"destination":…,"motor_stopped":bool,…}`. States: `idle`, `detecting`, `ready_to_travel`, `waiting_for_navigation`, `unloading`, `unloading_complete`, `retracting`, `all_complete`, `fault` |

**Handshake rules:**

- The navigator moves only for the exact request ID that the controller's fresh heartbeat authorises, and only while that heartbeat reports the motor stopped.
- The navigator re-checks the heartbeat before and during every drive or rotate action.
- The controller pushes only after an `arrived`/`holding` message with its own request ID, the right station and stationary status. It re-checks that on every camera frame.

---

## 8. What remains unverified, and how that affects testing

| Item | Status | Effect on safe testing |
|---|---|---|
| PWM waveform (oscilloscope / logic analyser) | **Not measured.** Waive it in menu 1 if you have no instrument. | You can't independently confirm what the pin outputs. You're relying on the register readback and on watching the motor. Keep the linkage disengaged and the cutoff in hand for first tests. |
| Motor battery voltage | **Not measured** (no multimeter). Waive it in menu 1 by giving the nominal 5 V. | A charged pack can exceed its nominal voltage. If motor current flows through the PCA9685 V+ terminal (6 V rating), measure it as soon as a meter is available. |
| Common ground | Confirmed by inspection, if you answered yes | The motor responding correctly to all three duties is consistent with a working ground, but is not proof of it |
| Real pulse width in µs | Unknown | Doesn't matter now: everything uses the register values that physically worked |
| MC29 behaviour when pulses stop | Unknown | The program never relies on it, and always writes neutral |
| Neutral / forward / reverse / stop | Must be re-observed (menu 4 → 1) | Required before any other powered option |
| Speeds, coast, ejection angle | Must be re-measured (menu 4 → 4 twice, then 4 → 5) | Required for single-block and delivery runs |
| Green signature | Default 2 (trained in PixyMon); live check optional (menu 3 → 3) | Usable now. If 2 turns out to be wrong, a green block faults as an unknown signature, which is a safe stop. |
| Green station route | Uses the existing blue branch route | Nothing to supply |
| Retraction | Not validated (menu 8 → 3) | Automatic retraction stays off. Retract from menu 8 and confirm home yourself. |

Press **L** in the main menu at any time to see every missing item and the menu option that fixes it.

---

## 9. Simulation tests: actual results

`python3 simulation_test.py` ran **59 tests: all passed** (Python 3.13, no hardware, no real ROS).

**Hardware-command regressions:**
- Startup writes only neutral 5780 on channel 12, after setting 50 Hz.
- Forward writes exactly 5600, neutral 5780 and reverse 6100, all on channel 12. Register readback is 5600, 5776 and 6096.
- The real `AdafruitPCA9685Driver` class, run against stand-in `board` / `busio` / `adafruit_pca9685` modules, makes the same calls as your manual commands.
- The quantisation helper matches the library.
- Forward below neutral and reverse above neutral are accepted. A value with the same register as neutral, or on the wrong side, is refused.
- "Faster" and "slower" move each duty away from or toward neutral in the correct numeric direction, and never reach neutral or exceed the offset limit.
- A channel change takes effect immediately, with neutral written on the old channel first.
- Every bounded movement ends with neutral: on timeout, stop key, navigation abort and Ctrl+C.
- A failed neutral write, or a readback that doesn't hold neutral, latches a "use the physical cutoff" fault and blocks further movement.

**Migration:**
- An old µs config becomes duty values with no leftover µs keys, and a backup is written.
- Red 1, yellow 3, X and −1, the camera thresholds, topics and 90° limit are all preserved. Green is added as null.
- Old motor and instrument checklist items are reset, and camera items are kept.
- A config from the previous version gets green = 2 while keeping all its motor calibration and checklist.
- A green signature you calibrated yourself is never overwritten.
- Fresh defaults are red 1, green 2, yellow 3.
- Running the migration a second time changes nothing.

**Delivery:**
- All **39** arrangements (3 + 9 + 27) run with motion direction −1. Each checks the colour order, the station trips (no extra trip for a repeated colour), that every block is off, neutral at the end, the travel bound under the limit, retraction near home and no motor command while driving.
- Also tested: no blocks loaded, a block already visible at startup, partial blocks, merged blobs, touching same-colour blocks, a false single-frame detection, temporary detection loss, camera disconnection and silence, invalid data, an unknown signature, navigation failure, wrong-station arrival, lost navigation heartbeat while unloading, the travel limit, position uncertainty, an uncertain final block, the manual stop key, Ctrl+C, missing calibration, restart after a crash mid-move, home not confirmed, neutral written before any print or navigation call, and the cumulative limit never reset.

**Both programs over an in-process fake rclpy:**
- A red/yellow/red delivery.
- A **red/green/yellow** delivery with the **default** settings (green on the blue branch).
- Green's recorded moves are identical to the original blue route; red and yellow moves are unchanged.
- A green/green delivery on a custom route.
- Green with `green_route:=none`: refused, the controller faults, the robot stays at START and the piston is at neutral.
- Unauthorised requests refused.
- A failed rotate action stops everything.

**Not tested:** anything physical, and real ROS 2 transport between the two programs.

---

## 10. Step-by-step guide on the robot

Placeholders below: `ROBOT_IP` is the IP address shown on the TurtleBot 4 display. `WINDOWS_USER` is your Windows user name (WSL path `/mnt/c/Users/WINDOWS_USER`).

### 10.1 Back up the existing project (on the robot)
```bash
ssh ubuntu@ROBOT_IP
cp -a ~/piston_delivery ~/piston_delivery_backup_$(date +%Y%m%d_%H%M)
ls ~ | grep piston_delivery
```

### 10.2 Transfer the files from your laptop without GitHub (in WSL on the laptop)
Unzip `piston_delivery_v2.zip` in Windows Downloads first.
```bash
cd /mnt/c/Users/WINDOWS_USER/Downloads/piston_delivery_v2
scp delivery_controller.py motor_controller.py pixy_controller.py navigation_interface.py \
    delivery_protocol.py trident_navigator.py config_manager.py simulation_test.py README.md \
    ubuntu@ROBOT_IP:~/piston_delivery/piston_delivery/
```
`config.json` and `piston_state.json` are deliberately not copied.

If your partner keeps a newer `trident_navigator.py` elsewhere, compare it with this one before replacing it. The only v2 changes are listed in section 6.

### 10.3 Migrate the configuration
```bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 config_manager.py          # preview only
```
The real migration happens automatically at the next program start, and a backup is kept.

### 10.4 Run the simulation tests on the robot
```bash
python3 simulation_test.py 2>&1 | tail -3      # expect: Ran 59 tests ... OK
```
On the robot, real rclpy may be visible if ROS is sourced. In that case the three fake-ROS test groups are skipped automatically, and you'll see a lower total with `skipped=` in the line above `OK`.

### 10.5 Verify the motor driver with the motor battery disconnected
```bash
python3 delivery_controller.py
```
Startup should print the frequency readback and `Neutral 5780 written to channel 12: register reads back 5776`.

Then choose menu **1**:
1. Answer **y** (battery disconnected).
2. Check the listed values: 5600→5600, 5780→5776, 6100→6096.
3. Answer the checklist. Use **w** for the waveform and for the battery voltage if you have no instruments; for the battery, give the nominal 5 V when asked.

### 10.6 Powered response test (menu 4 → 1)
- **Disengage the piston linkage** so the axle turns freely.
- Keep the physical cutoff in your hand, then connect the battery.
- Steps: neutral (3 s, check it stays still), forward 1 s (clockwise?), reverse 1 s (counter-clockwise?), a stop test with SPACE, and a short reverse.
- Every step prints the requested duty, the channel, the direction, the duration and the neutral readback.
- If forward turns counter-clockwise, answer `o`. The program offers to swap 5600 and 6100 exactly.

### 10.7 Find the slowest reliable speeds (menu 4 → 2, then 4 → 3)
- Linkage still disengaged.
- `j` jogs, `-` steps 16 toward neutral (slower), `+` steps 16 away (faster).
- Go slower until motion becomes unreliable, then go back one or two steps and press `a`.
- After accepting a new value, repeat 4 → 1.

### 10.8 Speeds, coast and ejection angle (menu 4 → 4 twice, then 4 → 5)
- **Re-engage the linkage** and keep the platform empty.
- 4 → 4: press SPACE at full extension, then at home, and estimate the coast in degrees. Do this two or three times.
- 4 → 5: step forward until the piston face reaches the platform edge, then press `m`.

### 10.9 Green signature (menu 3 → 3, optional check)
Green is already set to signature 2. To check it, answer **n** to re-learn and **y** to the live check, then place a green block fully in view and then half in view. Re-learn only if the check fails.

### 10.10 Full-visibility verification (menu 3 → 5)
Your earlier pass is kept. Re-run it if the camera or lighting has changed. It takes five placements.

### 10.11 Verify the piston home position (menu 8 → 2)
Look at the mechanism and confirm it's fully retracted. Also run menu 8 → 3 (validate retraction for partial and full extension) if you want automatic retraction, then enable it with 8 → 4.

### 10.12 Single-block test (menu 6)
Load one red or yellow block. The piston pushes until the block is fully visible, stops and prints the colour, signature and pixel data. Afterwards, retract from menu 8 → 1.

### 10.13 Standalone delivery (menu 7)
Load 1–3 blocks. When the program asks which station the robot is at, type `red`, `yellow` or `green` after you've moved the robot there by hand. Try R, G, RR, RYG and GYR.

### 10.14 Start your partner's navigation (terminal 1)
```bash
ssh ubuntu@ROBOT_IP
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
python3 trident_navigator.py          # green = original blue branch route by default
```
If your team normally runs `source /etc/turtlebot4/setup.bash`, run it in both terminals.

### 10.15 Start the delivery controller (terminal 2)
Source ROS **before** the venv so menu 9 can import rclpy:
```bash
ssh ubuntu@ROBOT_IP
source /opt/ros/jazzy/setup.bash
cd ~/piston_delivery/piston_delivery
source ~/motor_env/bin/activate
python3 delivery_controller.py
```

### 10.16 Verify communication (menu 9 → 2)
Listens for 5 s. Expect `/nav_status` with `"state": "idle"` and `"stations": [... "green"]`.

### 10.17 Full three-colour integrated test (menu 9 → 1)
Robot at START facing forward. Load red, yellow and green blocks (start with RYG, then GYR, then RRG). Watch:
- the robot drives only while the piston is stopped
- it waits at each station until unloading there is finished
- same-colour blocks are unloaded without an extra trip
- it returns to START at the end

### 10.18 Stopping safely
- **Piston:** SPACE or `s` during any movement. Ctrl+C anywhere writes neutral and exits. Menu 11 exits normally (neutral, then a register check).
- **Navigation:** Ctrl+C in terminal 1. A navigator that faulted stays stopped until you restart it.
- **Everything:**
  1. Ctrl+C the controller.
  2. Ctrl+C the navigator.
  3. **Open the physical motor cutoff.** The PCA9685 keeps outputting its last value after the program exits.
- **After any fault:** inspect the robot, then choose `A` in the menu and type `ACK`.

---

## 11. Remaining hardware calibration checklist

- [ ] Menu 1 re-answered (waveform and battery may be waived; cutoff tested)
- [ ] 4 → 1 powered response test with the linkage disengaged
- [ ] 4 → 2 / 4 → 3 slowest reliable forward and reverse duties (optional; 5600 and 6100 already work)
- [ ] 4 → 4 speeds and coast, at least twice, linkage engaged
- [ ] 4 → 5 ejection angle
- [ ] 3 → 3 green live check (optional; green = 2 is already set)
- [ ] 3 → 5 full-visibility check (re-run if the camera or lighting changed)
- [ ] 8 → 2 home confirmed; 8 → 3 retraction validated (only needed for automatic retraction)
- [ ] Battery voltage measured when a meter is available, especially if motor power goes through the PCA9685 V+ terminal

---

## 12. Software can't guarantee a stop

The PCA9685 keeps outputting its last value if Python crashes, the Pi freezes or I2C fails. Keep the physical cutoff within reach for every powered test.

A recommended improvement is a relay or MOSFET in the motor battery lead, held closed only while a Pi GPIO pin sends a steady heartbeat to a small watchdog circuit. Power is then cut automatically if the program stops, regardless of what the PCA9685 is outputting.
