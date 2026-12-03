"""
quick_demo.py - Quick Demo Mode: CONTINUOUS piston motion while the Pixy2 is scanned,
using the same direct PCA9685 commands that worked by hand:

    i2c = busio.I2C(board.SCL, board.SDA); pca = PCA9685(i2c, address=0x40)
    pca.frequency = 50; motor = pca.channels[12]; motor.duty_cycle = 5780

How it moves
  * The motor runs smoothly at the selected duty while the camera is polled WITHOUT blocking
    (the newest Pixy2 frame is taken if one has arrived; the loop never waits for the camera).
  * The moment a complete block is confirmed in consecutive frames, neutral 5780 is written -
    before any printing, logging or navigation message.
  * One continuous run may last at most MAX_CONTINUOUS_MOTOR_TIME = 3.0 s. If 3.0 s is reached
    before the expected block, neutral is written and a TIMEOUT fault is latched. Nothing moves
    again until you inspect the crank and type ACK. The motor is never restarted automatically.
  * Travel protection is a TIME BUDGET: total forward motor-on seconds allowed since the piston was
    last confirmed at home (your verified safe crank travel). It is never reset by a new station or
    a new block, only by confirming home.
  * Crank position is an ESTIMATE (forward motor-on seconds since home; there is no encoder).
    The duty can change with that estimate (beginning / middle / end regions) without stopping.
  * Automatic retraction is not performed in Quick Demo. Retract with motor_test.py.

Files
  demo_config.json        settings (prepopulated with the confirmed hardware values)
  demo_state.json         motor-on time counters, home flag, latched faults (survives restarts)
  demo_state_dryrun.json  the same for --dry-run, so dry runs never touch the real counters
"""

import copy
import json
import os
import time

import delivery_protocol as P
from config_manager import ConfigManager, _atomic_write_json, timestamp
from motor_controller import AdafruitPCA9685Driver, KeyWatcher, NullKeys, register_readback
from pixy_controller import BlockAnalyzer, BlockSequenceDetector, CameraError, Detection, Frame

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO_CONFIG_PATH = os.path.join(HERE, "demo_config.json")
DEMO_STATE_PATH = os.path.join(HERE, "demo_state.json")
DRY_RUN_STATE_PATH = os.path.join(HERE, "demo_state_dryrun.json")

MAX_CONTINUOUS_MOTOR_TIME = 3.0      # seconds - hard cap for ANY single continuous motor run
LOOP_SLEEP_S = 0.005                 # control loop period while the motor runs
FORWARD, REVERSE = "forward", "reverse"
REGIONS = ("beginning", "middle", "end")

CONFIRMED_HARDWARE = {
    "i2c_bus": 1, "i2c_address": 0x40, "channel": 12, "frequency_hz": 50,
    "neutral_duty": 5780, "forward_below_neutral": True,
}
CONFIRMED_CAMERA = {"red_signature": 1, "green_signature": 2, "yellow_signature": 3,
                    "motion_axis": "x", "motion_direction": -1}

DEFAULT_DEMO_CONFIG = {
    "_about": ("Quick Demo settings. Change them from the terminal: "
               "python3 delivery_controller.py --demo-setup   or   --demo-set KEY=VALUE"),
    "schema": 2,
    "hardware": dict(CONFIRMED_HARDWARE),
    "motion": {
        "MAX_CONTINUOUS_MOTOR_TIME": MAX_CONTINUOUS_MOTOR_TIME,
        "max_duty_offset": 800,          # never command farther than this from neutral
        "frame_timeout_s": 0.5,          # no new camera frame for this long while moving -> neutral + fault
        "dry_run_max_run_s": 15.0,       # --dry-run only (motor never energised): time to slide blocks by hand
        "dry_run_final_eject_s": 1.0,    # --dry-run only, when travel.final_eject_s is not set
    },
    "profiles": {r: {"forward_duty": 5600, "reverse_duty": 6100} for r in REGIONS},
    "regions": {
        "middle_starts_at_s": None,      # ESTIMATED crank position = forward motor-on seconds since home
        "end_starts_at_s": None,         # None = the whole stroke uses the 'beginning' duties
    },
    "travel": {                          # enter your VERIFIED values (never invented by the program)
        "forward_budget_s": None,        # total forward motor-on seconds from home to max safe extension
        "final_eject_s": None,           # continuous forward run that pushes the last block off (<= 3.0)
        "reverse_budget_s": None,        # total reverse motor-on seconds allowed (motor_test.py attached mode)
    },
    "retraction": {"auto_retract_enabled": False,
                   "_note": "Quick Demo never retracts automatically; use motor_test.py"},
    "camera": dict(CONFIRMED_CAMERA),
}

# Short names accepted by --demo-set
SET_ALIASES = {
    "forward_budget_s": "travel.forward_budget_s", "final_eject_s": "travel.final_eject_s",
    "reverse_budget_s": "travel.reverse_budget_s", "middle_starts_at_s": "regions.middle_starts_at_s",
    "end_starts_at_s": "regions.end_starts_at_s", "frame_timeout_s": "motion.frame_timeout_s",
    "forward_duty": "profiles.*.forward_duty", "reverse_duty": "profiles.*.reverse_duty",
    "neutral_duty": "hardware.neutral_duty",
}


class DemoFault(Exception):
    pass


class OperatorStop(Exception):
    pass


def _merge(defaults, loaded):
    out = copy.deepcopy(defaults)
    for k, v in (loaded or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def upgrade_demo_config(loaded):
    """Convert the earlier step-based demo_config.json (pulses/steps) to the time-budget format."""
    notes = []
    if loaded.get("schema", 1) >= 2:
        return loaded, notes
    data = copy.deepcopy(loaded)
    for region, prof in data.get("profiles", {}).items():
        for k in ("forward_pulse_s", "reverse_pulse_s"):
            if k in prof:
                prof.pop(k)
    if "regions" in data:
        if data["regions"].get("middle_starts_at_step") is not None or data["regions"].get("end_starts_at_step") is not None:
            notes.append("step-based region boundaries removed (they cannot be converted to seconds); "
                         "set middle_starts_at_s / end_starts_at_s if you need them")
        data["regions"] = {"middle_starts_at_s": None, "end_starts_at_s": None}
    lim = data.pop("limits", {}) or {}
    travel = data.setdefault("travel", {})
    if lim.get("max_forward_time_s") is not None:
        travel["forward_budget_s"] = lim["max_forward_time_s"]
        notes.append("forward_budget_s = your measured max_forward_time_s (%.3f s)" % lim["max_forward_time_s"])
    if lim.get("max_reverse_time_s") is not None:
        travel["reverse_budget_s"] = lim["max_reverse_time_s"]
        notes.append("reverse_budget_s = your measured max_reverse_time_s (%.3f s)" % lim["max_reverse_time_s"])
    if lim.get("final_eject_step") is not None:
        notes.append("final_eject_step cannot be converted to seconds; set final_eject_s")
    data.pop("records", None)
    for k in ("settle_s", "frames_per_look", "blank_look_retries", "dry_run_max_steps"):
        data.get("motion", {}).pop(k, None)
    data["schema"] = 2
    notes.append("demo_config.json converted to continuous motion (time budget instead of steps)")
    return data, notes


# ==========================================================================
# Settings
# ==========================================================================
class DemoConfig:
    def __init__(self, path=DEMO_CONFIG_PATH, main_config_path=None, autosave=True):
        self.path = path
        self.autosave = autosave
        self.notes = []
        if os.path.exists(path):
            with open(path) as handle:
                loaded, self.notes = upgrade_demo_config(json.load(handle))
            self.data = _merge(DEFAULT_DEMO_CONFIG, loaded)
            if self.notes:
                self.save()
        else:
            self.data = copy.deepcopy(DEFAULT_DEMO_CONFIG)
            self._seed_from_main(main_config_path)
            self.save()

    def _seed_from_main(self, main_config_path):
        path = main_config_path or os.path.join(os.path.dirname(os.path.abspath(self.path)), "config.json")
        if not os.path.exists(path):
            self.notes.append("no config.json found - using the confirmed hardware values only")
            return
        try:
            main = ConfigManager(path=path, autosave=False)
        except Exception as exc:
            self.notes.append("config.json not readable (%s) - using confirmed values" % exc)
            return
        c = main.camera
        for key in CONFIRMED_CAMERA:
            if c.get(key) is not None and c.get(key) != CONFIRMED_CAMERA[key]:
                self.notes.append("config.json camera.%s=%r kept (you calibrated it)" % (key, c[key]))
                self.data["camera"][key] = c[key]
        self.notes.append("camera thresholds and navigation topics are read from config.json")

    def save(self):
        if self.autosave:
            _atomic_write_json(self.path, self.data)

    @property
    def hw(self):
        return self.data["hardware"]

    @property
    def motion(self):
        return self.data["motion"]

    @property
    def travel(self):
        return self.data["travel"]

    def region_for(self, position_s):
        r = self.data["regions"]
        if r["end_starts_at_s"] is not None and position_s >= r["end_starts_at_s"]:
            return "end"
        if r["middle_starts_at_s"] is not None and position_s >= r["middle_starts_at_s"]:
            return "middle"
        return "beginning"

    def duty_at(self, direction, position_s):
        return int(self.data["profiles"][self.region_for(position_s)]["%s_duty" % direction])

    def duty_problem(self, direction, duty):
        n = self.hw["neutral_duty"]
        if not isinstance(duty, int) or isinstance(duty, bool):
            return "duty must be a whole number"
        if abs(duty - n) > self.motion["max_duty_offset"]:
            return "duty %d is more than %d from neutral %d" % (duty, self.motion["max_duty_offset"], n)
        if duty >> 4 == n >> 4:
            return "duty %d is the same register value as neutral (%d)" % (duty, register_readback(n))
        want_below = self.hw["forward_below_neutral"] if direction == FORWARD else not self.hw["forward_below_neutral"]
        if (duty < n) != want_below:
            return "%s duty must be %s neutral %d (got %d)" % (direction, "below" if want_below else "above", n, duty)
        return None

    @staticmethod
    def duration_problem(seconds):
        if not isinstance(seconds, (int, float)) or seconds <= 0:
            return "duration must be greater than 0"
        if seconds > MAX_CONTINUOUS_MOTOR_TIME:
            return "duration %.2f s exceeds MAX_CONTINUOUS_MOTOR_TIME %.1f s" % (seconds, MAX_CONTINUOUS_MOTOR_TIME)
        return None

    def config_problems(self):
        out = []
        for region in REGIONS:
            for direction in (FORWARD, REVERSE):
                d = self.duty_problem(direction, self.data["profiles"][region]["%s_duty" % direction])
                if d:
                    out.append("profiles.%s: %s" % (region, d))
        r = self.data["regions"]
        if r["middle_starts_at_s"] is not None and r["end_starts_at_s"] is not None \
                and r["end_starts_at_s"] <= r["middle_starts_at_s"]:
            out.append("regions.end_starts_at_s must be after regions.middle_starts_at_s")
        t = self.travel
        for key in ("forward_budget_s", "reverse_budget_s"):
            if t[key] is not None and (not isinstance(t[key], (int, float)) or t[key] <= 0):
                out.append("travel.%s must be a positive number of seconds" % key)
        if t["final_eject_s"] is not None:
            p = self.duration_problem(t["final_eject_s"])
            if p:
                out.append("travel.final_eject_s: " + p)
        return out

    def readiness_problems(self):
        """Why POWERED Quick Demo is disabled (empty list = enabled)."""
        out = self.config_problems()
        for key in ("forward_budget_s", "final_eject_s"):
            if self.travel[key] is None:
                out.append("travel.%s is not set -> python3 delivery_controller.py --demo-set %s=SECONDS "
                           "(use your verified value)" % (key, key))
        return out

    def set_value(self, key, text):
        """--demo-set KEY=VALUE. Returns a message; raises ValueError if refused (nothing saved)."""
        path = SET_ALIASES.get(key, key)
        if text.strip().lower() in ("none", "null", ""):
            value = None
        else:
            try:
                value = int(text) if path.endswith("_duty") else float(text)
            except ValueError:
                raise ValueError("%s needs a number (got %r)" % (key, text))
        if path.endswith("_duty") and value is None:
            raise ValueError("a duty cannot be empty")
        backup = copy.deepcopy(self.data)
        parts = path.split(".")
        targets = REGIONS if parts[1:2] == ["*"] else None
        if parts[0] not in self.data or (targets is None and len(parts) < 2):
            raise ValueError("unknown setting %r" % key)
        if targets:
            for region in targets:
                self.data["profiles"][region][parts[2]] = value
        else:
            node = self.data
            for p in parts[:-1]:
                if not isinstance(node.get(p), dict):
                    raise ValueError("unknown setting %r" % key)
                node = node[p]
            if parts[-1] not in node or parts[-1].startswith("_"):
                raise ValueError("unknown setting %r" % key)
            node[parts[-1]] = value
        problems = self.config_problems()
        if problems:
            self.data = backup
            raise ValueError("; ".join(problems))
        self.save()
        return "%s = %r saved" % (path, value)

    def lines(self):
        hw, t, reg = self.hw, self.travel, self.data["regions"]
        out = ["Motor: bus %d, address 0x%02X, channel %d, %d Hz, neutral %d (register %d), "
               "MAX_CONTINUOUS_MOTOR_TIME %.1f s" % (hw["i2c_bus"], hw["i2c_address"], hw["channel"],
                                                     hw["frequency_hz"], hw["neutral_duty"],
                                                     register_readback(hw["neutral_duty"]), MAX_CONTINUOUS_MOTOR_TIME),
               "Regions (ESTIMATED position = forward motor-on s since home): middle from %s s, end from %s s"
               % (reg["middle_starts_at_s"], reg["end_starts_at_s"])]
        for region in REGIONS:
            p = self.data["profiles"][region]
            out.append("  %-9s forward duty %d | reverse duty %d" % (region, p["forward_duty"], p["reverse_duty"]))
        out.append("Travel (your verified values): forward budget %s s, final ejection run %s s, reverse budget %s s"
                   % (t["forward_budget_s"], t["final_eject_s"], t["reverse_budget_s"]))
        c = self.data["camera"]
        out.append("Pixy2: red %s, green %s, yellow %s, motion %s %+d | automatic retraction: OFF" % (
            c["red_signature"], c["green_signature"], c["yellow_signature"], c["motion_axis"].upper(),
            c["motion_direction"]))
        return out


class DemoState:
    DEFAULT = {"home_verified": False, "position_known": False, "fwd_time_s": 0.0, "rev_time_s": 0.0,
               "moving": False, "fault": None, "updated": None}

    def __init__(self, path=DEMO_STATE_PATH, autosave=True):
        self.path, self.autosave = path, autosave
        self.data = dict(self.DEFAULT)
        if os.path.exists(path):
            try:
                with open(path) as handle:
                    loaded = json.load(handle)
                self.data.update({k: v for k, v in loaded.items() if k in self.DEFAULT})
            except ValueError:
                self.data.update(home_verified=False, fault="demo_state.json unreadable; position unknown")
        if self.data.get("moving"):
            self.data.update(moving=False, home_verified=False, position_known=False,
                             fault=self.data.get("fault") or "Program stopped while the motor was running. "
                             "Piston position is UNCERTAIN. Check it, move it home (motor_test.py or by hand "
                             "with motor power off), then confirm home.")
            self.save()

    def save(self):
        self.data["updated"] = timestamp()
        if self.autosave:
            _atomic_write_json(self.path, self.data)

    def update(self, **kw):
        self.data.update(kw)
        self.save()

    def confirm_home(self):
        self.update(home_verified=True, position_known=True, fwd_time_s=0.0, rev_time_s=0.0)

    def estimate_text(self):
        d = self.data
        return ("ESTIMATED piston position: %.2f s forward and %.2f s reverse motor-on time since home was "
                "last confirmed%s" % (d["fwd_time_s"], d["rev_time_s"],
                                      "" if d["home_verified"] else " (not at confirmed home)"))


# ==========================================================================
# Motor
# ==========================================================================
class DryRunDriver:
    """--dry-run: records requests, never touches the PCA9685."""

    def __init__(self):
        self.regs, self.writes, self.listeners = {}, [], []

    def set_frequency(self, hz):
        return float(hz)

    def write_duty(self, channel, duty):
        self.regs[channel] = register_readback(duty)
        self.writes.append((channel, duty))
        for fn in self.listeners:
            fn(channel, duty)

    def read_duty(self, channel):
        return self.regs.get(channel, 0)

    def close(self):
        pass


class DemoMotor:
    def __init__(self, dcfg, state, driver=None, dry_run=False, clock=time.monotonic,
                 sleep=time.sleep, log=print):
        self.dcfg, self.state, self.driver, self.dry_run = dcfg, state, driver, dry_run
        self.clock, self.sleep, self.log = clock, sleep, log
        self.last_neutral_ok, self.last_readback = None, None
        self.runs = []                 # (direction, [duties written], target_s, actual_s, outcome)
        self.connected = False
        self._run_start = None
        self._run_direction = None

    @property
    def channel(self):
        return int(self.dcfg.hw["channel"])

    @property
    def neutral_duty(self):
        return int(self.dcfg.hw["neutral_duty"])

    @property
    def fault(self):
        return self.state.data.get("fault")

    @property
    def max_run_s(self):
        """3.0 s for the real motor. --dry-run (never energised) uses its own simulated window."""
        return self.dcfg.motion["dry_run_max_run_s"] if self.dry_run else MAX_CONTINUOUS_MOTOR_TIME

    def connect(self):
        hw = self.dcfg.hw
        if self.driver is None:
            self.driver = DryRunDriver() if self.dry_run else AdafruitPCA9685Driver(hw["i2c_bus"], hw["i2c_address"])
        self.driver.set_frequency(hw["frequency_hz"])
        self.connected = True
        if not self.neutral():
            raise DemoFault(self.fault)

    def neutral(self):
        """Write neutral (3 tries) then read the register back. Failure latches a power-disconnect fault."""
        if self.driver is None:
            return True
        ok = False
        for _ in range(3):
            try:
                self.driver.write_duty(self.channel, self.neutral_duty)
                ok = True
                break
            except Exception:
                continue
        rb = None
        if ok:
            try:
                rb = self.driver.read_duty(self.channel)
            except Exception:
                rb = None
        ok = ok and rb is not None and abs(rb - self.neutral_duty) < 16
        self.last_neutral_ok, self.last_readback = ok, rb
        if not ok:
            self.state.update(fault="NEUTRAL NOT CONFIRMED (register readback %r). DISCONNECT MOTOR POWER "
                                    "NOW with the physical cutoff." % (rb,))
        return ok

    def neutral_text(self):
        if self.dry_run:
            return "[DRY RUN] motor not energised; neutral only recorded in software."
        if self.last_neutral_ok:
            return ("Neutral %d written to channel %d; register reads %s. Register readback is software only - "
                    "LOOK at the motor to confirm it stopped." % (self.neutral_duty, self.channel, self.last_readback))
        return "NEUTRAL NOT CONFIRMED. DISCONNECT MOTOR POWER NOW."

    def position_s(self):
        """ESTIMATED crank position: forward motor-on seconds since home (live during a forward run)."""
        pos = self.state.data["fwd_time_s"]
        if self._run_start is not None and self._run_direction == FORWARD:
            pos += self.clock() - self._run_start
        return pos

    def budget_left(self, direction):
        t = self.dcfg.travel
        if direction == FORWARD:
            return None if t["forward_budget_s"] is None else t["forward_budget_s"] - self.state.data["fwd_time_s"]
        return None if t["reverse_budget_s"] is None else t["reverse_budget_s"] - self.state.data["rev_time_s"]

    def run(self, direction, target_s=None, duty=None, poll=None, keys=None, enforce_budget=True):
        """
        One CONTINUOUS run. Duty follows the estimated crank position (region profiles) unless a fixed
        `duty` is given. Ends at the first of:
          poll() returns a value     -> ('detected', value)   [neutral written first]
          target_s reached           -> ('target', None)
          stop key                   -> OperatorStop
          budget used up             -> DemoFault (travel budget)
          max run time reached       -> DemoFault TIMEOUT (latched; ACK needed)
        Any exception (camera, navigation, keyboard interrupt) writes neutral first, then propagates.
        Returns (outcome, value, actual_seconds).
        """
        if self.fault:
            raise DemoFault("fault latched: %s" % self.fault)
        if not self.connected:
            raise DemoFault("motor not initialised")
        if target_s is not None:
            problem = self.dcfg.duration_problem(target_s) if not self.dry_run else None
            if problem:
                raise DemoFault("movement refused: " + problem)
        if duty is not None:
            problem = self.dcfg.duty_problem(direction, duty)
            if problem:
                raise DemoFault("movement refused: " + problem)
        limit = self.max_run_s
        budget = self.budget_left(direction) if enforce_budget else None
        if enforce_budget and budget is None:
            raise DemoFault("%s travel budget not set (python3 delivery_controller.py --demo-set %s_budget_s=SECONDS)"
                            % (direction, direction))
        if budget is not None and target_s is not None and target_s > budget + 1e-9:
            raise DemoFault("movement refused: %.2f s would exceed the remaining %s travel budget (%.2f s)"
                            % (target_s, direction, budget))
        if budget is not None and budget <= 0:
            raise DemoFault("%s travel budget used up (%.2f s since home). Retract, confirm home." % (
                direction, self.state.data["fwd_time_s" if direction == FORWARD else "rev_time_s"]))
        keys = keys or NullKeys()
        written = []
        outcome, value = None, None
        self.state.update(moving=True)                     # saved BEFORE energising
        t0 = self.clock()
        self._run_start, self._run_direction = t0, direction
        current = None
        try:
            while True:
                elapsed = self.clock() - t0
                want = duty if duty is not None else self.dcfg.duty_at(direction, self.position_s())
                if want != current:
                    if current is not None:
                        problem = self.dcfg.duty_problem(direction, want)
                        if problem:
                            raise DemoFault("region duty refused: " + problem)
                    elif duty is None:
                        problem = self.dcfg.duty_problem(direction, want)
                        if problem:
                            raise DemoFault("movement refused: " + problem)
                    self.driver.write_duty(self.channel, int(want))
                    current = want
                    written.append(int(want))
                if target_s is not None and elapsed >= target_s:
                    outcome = "target"
                    break
                if elapsed >= limit:
                    outcome = "timeout"
                    break
                if budget is not None and elapsed >= budget:
                    outcome = "budget"
                    break
                if keys.poll() in (" ", "s", "q"):
                    outcome = "key"
                    break
                if poll is not None:
                    value = poll()
                    if value is not None:
                        outcome = "detected"
                        break
                self.sleep(LOOP_SLEEP_S)
        finally:
            ok = self.neutral()                                 # FIRST thing after the loop
            actual = self.clock() - t0
            self._run_start = self._run_direction = None
            d = self.state.data
            key = "fwd_time_s" if direction == FORWARD else "rev_time_s"
            d[key] = round(d[key] + actual, 4)
            d["moving"] = not ok
            d["home_verified"] = False
            self.state.save()
            self.runs.append((direction, written, target_s, actual, outcome))
        if not ok:
            raise DemoFault(self.fault)
        if outcome == "timeout":
            if self.dry_run:
                raise DemoFault("[DRY RUN] simulated run window of %.0f s ended before the expected block" % limit)
            self.state.update(fault="TIMEOUT: the motor ran %.1f s (MAX_CONTINUOUS_MOTOR_TIME) without the "
                                    "expected block. Neutral was written. Check the crank and blocks, then type ACK."
                              % MAX_CONTINUOUS_MOTOR_TIME)
            raise DemoFault(self.fault)
        if outcome == "budget":
            raise DemoFault("%s travel budget used up (%.2f s of %.2f s since home)" % (
                direction, self.state.data["fwd_time_s" if direction == FORWARD else "rev_time_s"],
                self.dcfg.travel["%s_budget_s" % direction]))
        if outcome == "key":
            raise OperatorStop("stopped by operator key")
        return outcome, value, actual

    def close(self):
        try:
            self.neutral()
        finally:
            if self.driver is not None and not isinstance(self.driver, DryRunDriver):
                try:
                    self.driver.close()
                except Exception:
                    pass


# ==========================================================================
# Keyboard-simulated camera (dry run without a Pixy2)
# ==========================================================================
class KeyboardCamera:
    """You type the loaded colours; the simulated front block slides toward the edge while the
    (simulated) motor runs and 'falls' after `seconds_per_block` of simulated forward time."""
    W, H = 316, 208
    SIZE = 110

    def __init__(self, colors, cam_cfg, position_fn, seconds_per_block=0.8):
        self.colors = list(colors)
        self.sig = {c: cam_cfg["%s_signature" % c] for c in ("red", "yellow", "green")}
        self.direction = int(cam_cfg.get("motion_direction") or 1)
        self.position_fn = position_fn
        self.spb = seconds_per_block
        self.seq = 0
        self.info = {"width": self.W, "height": self.H}

    def _frame(self):
        pos = self.position_fn()
        index = int(pos // self.spb)
        frac = (pos % self.spb) / self.spb
        dets = []
        if index < len(self.colors):
            lead = 200 + 100 * frac
            lo, hi = lead - self.SIZE, min(lead, self.W)
            x = (lo + hi) / 2.0
            if self.direction < 0:
                x = self.W - x
            dets.append(Detection(self.sig[self.colors[index]], int(x), 104, int(hi - lo), self.SIZE, 1, 10))
        self.seq += 1
        return Frame(self.seq, time.monotonic(), self.W, self.H, dets)

    def latest(self):
        return self._frame()

    def wait_for_frame(self, after_seq, timeout):
        return self._frame()

    def close(self):
        pass


# ==========================================================================
# Continuous delivery sequence
# ==========================================================================
class DemoSequencer:
    def __init__(self, dcfg, cam_cfg, motor, camera, nav, ask, log=print, keys_cm=None,
                 dry_run=False, sleep=time.sleep):
        self.dcfg, self.motor, self.camera, self.nav = dcfg, motor, camera, nav
        self.ask, self.log = ask, log
        self.keys_cm = keys_cm or (lambda: KeyWatcher())
        self.dry_run, self.sleep = dry_run, sleep
        cam = dict(cam_cfg)
        cam.update({k: dcfg.data["camera"][k] for k in CONFIRMED_CAMERA})
        self.cam_cfg = cam
        self.analyzer = BlockAnalyzer(cam)
        self.total = self.delivered = 0
        self.label = "[SIMULATED - motor NOT energised] " if dry_run else ""

    @property
    def state(self):
        return self.motor.state.data

    def make_poll(self, detector, nav_check):
        """Nonblocking: takes the newest frame if one has arrived; never waits for the camera."""
        latest = self.camera.latest()
        box = {"seq": latest.seq if latest is not None else 0, "last_new": self.motor.clock()}
        frame_timeout = self.dcfg.motion["frame_timeout_s"]

        def poll():
            ok, reason = nav_check()
            if not ok:
                raise DemoFault("navigation condition lost: %s" % reason)
            try:
                frame = self.camera.latest()
            except CameraError as exc:
                raise DemoFault("camera communication failed: %s" % exc)
            now = self.motor.clock()
            if frame is None or frame.seq == box["seq"]:
                if now - box["last_new"] > frame_timeout:
                    raise DemoFault("no new camera frame for %.2f s while the motor was running" % frame_timeout)
                return None
            box["seq"], box["last_new"] = frame.seq, now
            kind, value = detector.update(self.analyzer.analyze(frame))
            if kind == "fault":
                raise DemoFault("uncertain block identification: %s" % value)
            return value if kind == "new" else None
        return poll

    def look_still(self, detector, frames=3):
        """Motor at neutral: read a few fresh frames (used before the first run)."""
        seq = 0
        for _ in range(max(frames, self.cam_cfg["confirm_frames"])):
            try:
                frame = self.camera.wait_for_frame(seq, self.cam_cfg.get("frame_timeout_s", 0.5) * 2)
            except CameraError as exc:
                raise DemoFault("camera communication failed: %s" % exc)
            if frame is None:
                raise DemoFault("camera delivered no frame")
            seq = frame.seq
            kind, value = detector.update(self.analyzer.analyze(frame))
            if kind == "new":
                return value
            if kind == "fault":
                raise DemoFault("uncertain block identification: %s" % value)
        return None

    def run_until_block(self, detector, nav_check):
        with self.keys_cm() as keys:
            _, blob, _ = self.motor.run(FORWARD, poll=self.make_poll(detector, nav_check), keys=keys,
                                        enforce_budget=self._enforce())
        return blob

    def _enforce(self):
        return not (self.dry_run and self.dcfg.travel["forward_budget_s"] is None)

    def find_first(self):
        det = BlockSequenceDetector(self.analyzer, "first")
        blob = self.look_still(det)
        if blob is not None:
            self.log("A full %s block is already visible - no piston movement needed." % blob.color)
            return blob
        self.nav.announce(P.UNL_DETECTING, delivered=0, total=self.total)
        blob = self.run_until_block(det, self.nav.stationary_ok)
        self.log("%sFirst block: %s (neutral written on detection). %s" % (
            self.label, blob.color.upper(), self.motor.state.estimate_text()))
        return blob

    def travel(self, color):
        self.log("Requesting navigation to the %s station (piston at neutral)." % color.upper())
        req = self.nav.request_destination(color)
        self.nav.wait_for_arrival(req, color)
        self.log("Robot at the %s station and stationary." % color.upper())
        return req

    def unload_to_next(self, current, req, station):
        self.nav.announce(P.UNL_UNLOADING, active_req=req, color=station, delivered=self.delivered, total=self.total)
        det = BlockSequenceDetector(self.analyzer, "next", reference=current)
        return self.run_until_block(det, lambda: self.nav.holding_ok(req, station))

    def final_eject(self, current, req, station):
        target = self.dcfg.travel["final_eject_s"]
        if target is None and self.dry_run:
            target = self.dcfg.motion["dry_run_final_eject_s"]
        self.nav.announce(P.UNL_UNLOADING, active_req=req, color=station, delivered=self.delivered, total=self.total)
        det = BlockSequenceDetector(self.analyzer, "next", reference=current)
        with self.keys_cm() as keys:
            outcome, blob, _ = self.motor.run(FORWARD, target_s=target, keys=keys, enforce_budget=self._enforce(),
                                              poll=self.make_poll(det, lambda: self.nav.holding_ok(req, station)))
        if outcome == "detected":
            raise DemoFault("another %s block appeared during the final ejection - more blocks loaded than the "
                            "%d declared?" % (blob.color, self.total))
        seen = n = 0
        seq = 0
        for _ in range(6):
            try:
                frame = self.camera.wait_for_frame(seq, 1.0)
            except CameraError as exc:
                raise DemoFault("camera failed during the final check (%s) - confirm the last block manually" % exc)
            if frame is None:
                raise DemoFault("camera silent during the final check - confirm the last block manually")
            seq = frame.seq
            n += 1
            an = self.analyzer.analyze(frame)
            if an.leading is not None and an.leading.color is not None and an.leading.perp >= 0.5 * current.perp:
                seen += 1
        if seen * 2 >= n:
            raise DemoFault("final %s block still visible after the %.2f s ejection run - manual confirmation "
                            "required" % (current.color, target))
        self.log("%sFinal block no longer visible after the ejection run (INFERRED delivered, no ejection sensor)."
                 % self.label)

    def run(self, n_blocks):
        result = {"status": "fault", "delivered": 0, "colors": [], "trips": [], "message": "",
                  "simulated": self.dry_run}
        problems = [] if self.dry_run else self.dcfg.readiness_problems()
        if self.dry_run:
            problems = self.dcfg.config_problems()
        if n_blocks not in (1, 2, 3):
            problems.append("number of loaded blocks must be 1, 2 or 3 (got %r)" % (n_blocks,))
        if self.motor.fault:
            problems.insert(0, "fault latched: %s" % self.motor.fault)
        if not self.state["home_verified"] or self.state["fwd_time_s"] or self.state["rev_time_s"]:
            problems.append("piston home not confirmed")
        if problems:
            result["message"] = "refused: " + "; ".join(problems)
            return result
        self.total, self.delivered = n_blocks, 0
        req = station = None
        try:
            current = self.find_first()
            result["colors"].append(current.color)
            while True:
                if station != current.color:
                    req = self.travel(current.color)
                    station = current.color
                    result["trips"].append(station)
                if self.total - self.delivered == 1:
                    self.final_eject(current, req, station)
                    self.delivered += 1
                    break
                nxt = self.unload_to_next(current, req, station)
                self.delivered += 1
                self.log("%sBlock %d delivered at %s (INFERRED: next block %s fully visible). %s" % (
                    self.label, self.delivered, station.upper(), nxt.color.upper(), self.motor.state.estimate_text()))
                result["colors"].append(nxt.color)
                current = nxt
            result["delivered"] = self.delivered
            self.nav.announce(P.UNL_UNLOADING_COMPLETE, active_req=req, delivered=self.delivered, total=self.total)
            self.log("Piston left extended (automatic retraction is OFF). Retract later with: python3 motor_test.py")
            rs = self.nav.request_return_start()
            self.nav.announce(P.UNL_ALL_COMPLETE, next_req=rs, delivered=self.delivered, total=self.total)
            result.update(status="complete", message="%sdelivered %d" % (self.label, self.delivered))
            return result
        except OperatorStop as exc:
            self.motor.neutral()
            self.motor.state.update(fault=self.motor.fault or "Operator stop after %d block(s). Check the robot, "
                                    "then type ACK." % self.delivered)
            self.nav.announce(P.UNL_FAULT, detail=str(exc))
            result.update(status="stopped", delivered=self.delivered, message=str(exc))
            return result
        except Exception as exc:
            self.motor.neutral()
            if not self.motor.fault:
                self.motor.state.update(fault="%s (after %d delivered)" % (exc, self.delivered))
            try:
                self.nav.announce(P.UNL_FAULT, detail=str(exc))
            except Exception:
                pass
            result.update(status="fault", delivered=self.delivered, message=str(exc))
            return result
        except BaseException:
            self.motor.neutral()
            try:
                self.nav.announce(P.UNL_FAULT, detail="interrupted")
            except Exception:
                pass
            raise
        finally:
            self.motor.neutral()


# ==========================================================================
# Terminal helpers and the short settings editor
# ==========================================================================
def _ask(prompt):
    while True:
        a = input(prompt + " [y/n] ").strip().lower()
        if a in ("y", "yes"):
            return True
        if a in ("n", "no"):
            return False


def acknowledge_fault(state):
    if not state.data.get("fault"):
        return True
    print("\n!! FAULT: %s" % state.data["fault"])
    if input("Inspect the robot. Type ACK to clear the fault (anything else keeps it): ").strip() == "ACK":
        state.update(fault=None)
        return True
    return False


def confirm_home(state):
    print("  " + state.estimate_text())
    if _ask("Look at the crank: is the piston FULLY RETRACTED at home right now?"):
        state.confirm_home()
        print("  Home confirmed. Motor-on time counters reset to 0.")
        return True
    print("  Not confirmed. Move it home (python3 motor_test.py, or by hand with motor power off) and try again.")
    return False


EDITABLE = [
    ("travel.forward_budget_s", "Forward travel budget: total forward motor-on seconds from home to max SAFE extension"),
    ("travel.final_eject_s", "Final ejection run: seconds of forward motion that push the last block off (<= 3.0)"),
    ("travel.reverse_budget_s", "Reverse budget for motor_test.py attached mode (seconds, optional)"),
    ("profiles.beginning.forward_duty", "Beginning-region forward duty (below 5780)"),
    ("profiles.middle.forward_duty", "Middle-region forward duty"),
    ("profiles.end.forward_duty", "End-region forward duty"),
    ("profiles.beginning.reverse_duty", "Beginning-region reverse duty (above 5780)"),
    ("profiles.middle.reverse_duty", "Middle-region reverse duty"),
    ("profiles.end.reverse_duty", "End-region reverse duty"),
    ("regions.middle_starts_at_s", "Middle region starts at this ESTIMATED position (forward s; none = unused)"),
    ("regions.end_starts_at_s", "End region starts at (forward s; none = unused)"),
    ("motion.frame_timeout_s", "Camera frame timeout while moving (s)"),
]


def _get(data, path):
    node = data
    for p in path.split("."):
        node = node[p]
    return node


def run_setup(dcfg):
    print("\n=== QUICK DEMO SETTINGS === (%s)" % dcfg.path)
    print("Press Enter to keep a value, type a number to change it, or 'none' to clear it.")
    print("Enter only values you have VERIFIED on the real crank.")
    for path, text in EDITABLE:
        current = _get(dcfg.data, path)
        answer = input("%s\n  %s [%s]: " % (text, path, current)).strip()
        if not answer:
            continue
        try:
            print("  " + dcfg.set_value(path, answer))
        except ValueError as exc:
            print("  NOT saved: %s" % exc)
    print()
    for line in dcfg.lines():
        print("  " + line)
    problems = dcfg.readiness_problems()
    print("POWERED Quick Demo: %s" % ("ENABLED" if not problems else "DISABLED until:"))
    for p in problems:
        print("   - " + p)


def apply_set_args(pairs, dcfg=None):
    """--demo-set KEY=VALUE [KEY=VALUE ...]. Returns True if everything was saved."""
    dcfg = dcfg or DemoConfig()
    ok = True
    for pair in pairs:
        if "=" not in pair:
            print("ignored %r (use KEY=VALUE)" % pair)
            ok = False
            continue
        key, value = pair.split("=", 1)
        try:
            print(dcfg.set_value(key.strip(), value.strip()))
        except ValueError as exc:
            print("NOT saved %s: %s" % (key, exc))
            ok = False
    for line in dcfg.lines():
        print("  " + line)
    problems = dcfg.readiness_problems()
    print("POWERED Quick Demo: %s" % ("ENABLED" if not problems else "DISABLED until: " + "; ".join(problems)))
    return ok


# ==========================================================================
# Quick Demo startup
# ==========================================================================
def _open_navigation(nav_cfg, force_standalone, log=print):
    from navigation_interface import Ros2Navigation, StandaloneNavigation
    if force_standalone:
        return StandaloneNavigation(), "terminal (you confirm each arrival)"
    try:
        nav = Ros2Navigation(nav_cfg, log=log)
    except Exception as exc:
        log("ROS 2 not available (%s)." % exc)
        nav = None
    if nav is not None:
        deadline = time.monotonic() + 5.0
        reason = ""
        while time.monotonic() < deadline:
            ok, reason = nav.stationary_ok()
            if ok:
                return nav, "ROS 2: trident_navigator responding"
            time.sleep(0.2)
        log("Navigation program not ready: %s" % reason)
        nav.close()
    if _ask("Use TERMINAL navigation instead (you drive/confirm arrivals yourself)?"):
        return StandaloneNavigation(), "terminal (you confirm each arrival)"
    return None, "none"


def run_quick_demo(dry_run=False, force_standalone=False, sim_camera=False, driver=None, camera=None,
                   main_cfg=None):
    from pixy_controller import PixyCamera
    cfgm = main_cfg or ConfigManager()
    dcfg = DemoConfig()
    state = DemoState(DRY_RUN_STATE_PATH if dry_run else DEMO_STATE_PATH)
    for note in dcfg.notes:
        print("  (settings) " + note)
    title = "QUICK DEMO - DRY RUN (motor NOT energised; unloading is SIMULATED)" if dry_run else "QUICK DEMO"
    print("\n================ %s ================" % title)
    if not dry_run:
        print("SAFETY: keep the physical motor power cutoff in your hand. Software cannot guarantee a stop.")
        problems = dcfg.readiness_problems()
        if problems:
            print("POWERED Quick Demo is DISABLED until:")
            for p in problems:
                print("   - " + p)
            print("Enter your verified values: python3 delivery_controller.py --demo-set forward_budget_s=SECONDS "
                  "final_eject_s=SECONDS")
            print("Or run the motor-disabled demo now: python3 delivery_controller.py --demo --dry-run")
            return None
    motor = DemoMotor(dcfg, state, driver=None if dry_run else driver, dry_run=dry_run)
    own_camera = camera is None
    nav = None
    try:
        try:
            motor.connect()
            print("[1] Motor: " + motor.neutral_text())
        except Exception as exc:
            print("[1] Motor NOT available: %s" % exc)
            print("    Try: python3 delivery_controller.py --demo --dry-run")
            return None
        if camera is None and not sim_camera:
            try:
                camera = PixyCamera(cfgm.camera)
                info = camera.open()
                print("[2] Pixy2: %dx%d frames" % (info["width"], info["height"]))
            except Exception as exc:
                print("[2] Pixy2 NOT available: %s" % exc)
                camera = None
                if not dry_run:
                    return None
                if not _ask("Use a KEYBOARD-SIMULATED camera (you type the block colours)?"):
                    return None
        if camera is None:
            print("[2] Camera: KEYBOARD-SIMULATED (you will type the block colours)")
        nav, nav_text = _open_navigation(cfgm.navigation, force_standalone)
        if nav is None:
            return None
        print("[3] Navigation: " + nav_text)
        print("[4] Saved settings (demo_config.json):")
        for line in dcfg.lines():
            print("    " + line)
        if not acknowledge_fault(state):
            return None
        print("[5] Piston home")
        if not confirm_home(state):
            return None
        while True:
            text = input("[6] How many blocks are loaded? (1, 2 or 3; 0 = cancel): ").strip()
            if text in ("0", "1", "2", "3"):
                break
        n = int(text)
        if n == 0:
            return None
        if camera is None:
            colors = ""
            while len(colors) != n or any(ch not in "ryg" for ch in colors):
                colors = input("    Simulated camera: type the %d colour(s) front to back, e.g. ryg: " % n).strip().lower()
            camera = KeyboardCamera([{"r": "red", "y": "yellow", "g": "green"}[ch] for ch in colors],
                                    dcfg.data["camera"], motor.position_s)
        elif dry_run:
            print("    Real camera, motor disabled: slide the blocks by hand toward the edge while it 'unloads'.")
        if not dry_run and not _ask("Cutoff in your hand and robot at START?"):
            return None
        if input("[7] Type GO to start the delivery: ").strip().upper() != "GO":
            return None
        seq = DemoSequencer(dcfg, cfgm.camera, motor, camera, nav, ask=_ask, dry_run=dry_run)
        print("[8] Running. SPACE or s stops the piston; Ctrl+C stops everything.")
        result = seq.run(n)
        print("\nRESULT: %s - %s | colours %s | stations %s" % (
            result["status"].upper(), result["message"], result["colors"], result["trips"]))
        if result["status"] != "complete":
            print(state.data.get("fault") or "")
        return result
    finally:
        if motor.connected:
            motor.neutral()
            print(motor.neutral_text())
        if nav is not None:
            try:
                nav.close()
            except Exception:
                pass
        if own_camera and camera is not None:
            try:
                camera.close()
            except Exception:
                pass


def run_setup_entry(driver=None):
    """--demo-setup: a single short list of values. No motor movement, no calibration procedure."""
    run_setup(DemoConfig())
