"""
config_manager.py - Loading, saving, validating and MIGRATING config.json, plus
the separate runtime file piston_state.json.

config.json        : hardware settings + calibration results + safety checklist.
piston_state.json  : piston position estimate, "home verified" flag, latched fault.

Schema history
  1  pulse widths in microseconds (neutral_us / forward_us / reverse_us), red+yellow
  2  RAW PCA9685 duty-cycle values exactly as typed in Python
     (pca.channels[12].duty_cycle = 5780), red+yellow+green
  3  team-trained Pixy2 signatures as defaults (red 1, green 2, yellow 3); a missing
     green signature is filled with 2 (an existing value is never overwritten)

An old (schema 1) config.json is migrated automatically the first time it is
loaded. A copy of the original is saved first as config.json.v1-backup.
Run  `python3 config_manager.py`  to see what the migration does without saving.
"""

import copy
import json
import os
import shutil
import sys
import tempfile
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config.json")
STATE_PATH = os.path.join(HERE, "piston_state.json")

SCHEMA_VERSION = 3
BLOCK_COLORS = ("red", "yellow", "green")

# Confirmed by the team with direct Python commands on the TurtleBot 4:
#   pca.frequency = 50; pca.channels[12].duty_cycle = 5600 / 5780 / 6100
CONFIRMED_MOTOR = {
    "channel": 12,
    "target_frequency_hz": 50.0,
    "forward_duty": 5600,     # piston EXTENDS (clockwise) - numerically BELOW neutral
    "neutral_duty": 5780,     # motor stops (library reads back 5776: 12-bit resolution)
    "reverse_duty": 6100,     # piston RETRACTS (counter-clockwise) - ABOVE neutral
}

# Trained in PixyMon by the team. Defaults only - each can be re-learned in menu 3.
CONFIRMED_SIGNATURES = {"red_signature": 1, "green_signature": 2, "yellow_signature": 3}

# --------------------------------------------------------------------------
# Defaults. `None` = must be measured; the program refuses to use it until a
# calibration routine fills it in.
# --------------------------------------------------------------------------
DEFAULT_CONFIG = {
    "schema_version": SCHEMA_VERSION,
    "motor": {
        "i2c_bus": 1,
        "i2c_address": 0x40,
        "channel": CONFIRMED_MOTOR["channel"],
        "target_frequency_hz": CONFIRMED_MOTOR["target_frequency_hz"],
        # RAW duty-cycle values (Adafruit 16-bit duty_cycle units, 0..65535).
        # The PCA9685 is 12-bit, so the chip keeps duty >> 4 and the library reads
        # back (duty >> 4) << 4. One 12-bit step = 16 duty units.
        "neutral_duty": CONFIRMED_MOTOR["neutral_duty"],
        "forward_duty": CONFIRMED_MOTOR["forward_duty"],
        "reverse_duty": CONFIRMED_MOTOR["reverse_duty"],
        "duty_step": 16,
        "max_duty_offset": 800,            # hard clamp: never command farther than this from neutral
        "jog_duration_s": 1.0,             # one bounded manual/calibration jog
        "max_move_duration_s": 60.0,       # hard cap on ANY single movement
        "direction_change_delay_s": 0.5,
        "forward_deg_per_s": None,
        "reverse_deg_per_s": None,
        "forward_speed_trials": [],
        "reverse_speed_trials": [],
        "speed_uncertainty_fraction": 0.10,
        "forward_overrun_deg": None,
        "reverse_overrun_deg": None,
        "stop_latency_s": None,
        "max_extension_deg": 90.0,
        "extension_safety_margin_deg": 5.0,
        "reverse_past_home_margin_deg": 5.0,
        "max_position_uncertainty_deg": 25.0,
        "eject_angle_deg": None,
        "eject_margin_deg": 3.0,
        "auto_retract_enabled": False,
        "retraction_validated": False,
        "home_switch": {"enabled": False, "gpio_pin": None, "active_low": True},
    },
    "camera": {
        "program": "color_connected_components",
        "red_signature": CONFIRMED_SIGNATURES["red_signature"],
        "yellow_signature": CONFIRMED_SIGNATURES["yellow_signature"],
        "green_signature": CONFIRMED_SIGNATURES["green_signature"],
        "motion_axis": None,
        "motion_direction": None,
        "edge_clearance_px": 2,
        "min_extent_ratio": 0.90,
        "new_block_jump_fraction": 0.50,
        "size_tolerance_fraction": 0.30,
        "confirm_frames": 2,
        "frame_timeout_s": 0.5,
        "block_size_px_min": None,
        "block_size_px_max": None,
        "pixy_search_paths": ["~/pixy2/build/python_demos"],
    },
    "navigation": {
        "request_topic": "/target_color",
        "nav_status_topic": "/nav_status",
        "unload_status_topic": "/unload_status",
        "heartbeat_timeout_s": 3.0,
        "ack_timeout_s": 10.0,
        "travel_timeout_s": 300.0,
    },
    "verification": {},
}

VERIFICATION_ITEMS = {
    "i2c_communication": "PCA9685 answers on the configured I2C bus/address",
    "pwm_frequency_software": "PCA9685 frequency set and read back near the target (software readback)",
    "pwm_waveform": "PWM signal measured on the pin with an oscilloscope/logic analyser (may be WAIVED)",
    "mc29_signal_spec": "MC29 wiring order and signal type confirmed",
    "common_ground": "PCA9685 GND, MC29 ground and motor battery negative connected",
    "motor_battery_voltage": "Motor battery within the PCA9685 V+ rating (measured, or WAIVED if no meter)",
    "physical_cutoff": "Physical motor power cutoff installed and tested",
    "pwm_channel": "Motor physically responds on the configured PCA9685 channel",
    "neutral_stops_motor": "Neutral duty keeps the motor physically still",
    "forward_direction": "Forward duty turns the axle clockwise (piston extends)",
    "reverse_direction": "Reverse duty turns the axle counter-clockwise (piston retracts)",
    "stop_reliable": "Neutral command stops the motor promptly every time (observed)",
    "forward_speed": "Forward speed measured (>= 2 trials) at the current forward duty",
    "reverse_speed": "Reverse speed measured (>= 2 trials) at the current reverse duty",
    "eject_angle": "Ejection angle measured (piston face reaches platform edge)",
    "camera_signatures": "Pixy2 signature IDs for red and yellow identified from live blocks",
    "camera_green_signature": "RECOMMENDED: green signature 2 checked with a live green block (full/partial)",
    "camera_motion": "Image axis/direction of block motion identified",
    "camera_full_visibility": "Live check: partial / merged blocks not accepted as a full block",
}

_WIRING = ["i2c_communication", "pwm_frequency_software", "pwm_waveform", "mc29_signal_spec",
           "common_ground", "motor_battery_voltage", "physical_cutoff"]
_BASIC_POWERED = _WIRING + ["pwm_channel", "neutral_stops_motor", "forward_direction",
                            "reverse_direction", "stop_reliable"]
_TIMED = _BASIC_POWERED + ["forward_speed", "reverse_speed"]
_CAMERA = ["camera_signatures", "camera_motion", "camera_full_visibility"]

REQUIREMENTS = {
    "powered_calibration": _WIRING,
    "manual_motor": _BASIC_POWERED,
    "timed_motion": _TIMED,
    "camera": _CAMERA,
    "single_block": _TIMED + _CAMERA,
    "delivery": _TIMED + _CAMERA + ["eject_angle"],
}

REQUIRED_VALUES = {
    "timed_motion": [("motor", "forward_deg_per_s"), ("motor", "reverse_deg_per_s"),
                     ("motor", "forward_overrun_deg"), ("motor", "reverse_overrun_deg")],
    "camera": [("camera", "red_signature"), ("camera", "yellow_signature"),
               ("camera", "motion_axis"), ("camera", "motion_direction")],
}
REQUIRED_VALUES["single_block"] = REQUIRED_VALUES["timed_motion"] + REQUIRED_VALUES["camera"]
REQUIRED_VALUES["delivery"] = REQUIRED_VALUES["single_block"] + [
    ("camera", "green_signature"), ("motor", "eject_angle_deg")]

FIX_MENU = {
    "i2c_communication": "menu 1 (Hardware diagnostics)",
    "pwm_frequency_software": "menu 1 (Hardware diagnostics)",
    "pwm_waveform": "menu 1 (Hardware diagnostics) - answer 'w' if you have no oscilloscope",
    "mc29_signal_spec": "menu 1 (Hardware diagnostics)",
    "common_ground": "menu 1 (Hardware diagnostics)",
    "motor_battery_voltage": "menu 1 (Hardware diagnostics) - answer 'w' if you have no multimeter",
    "physical_cutoff": "menu 1 (Hardware diagnostics)",
    "pwm_channel": "menu 4 -> 1 (Powered response test)",
    "neutral_stops_motor": "menu 4 -> 1 (Powered response test)",
    "forward_direction": "menu 4 -> 1 (Powered response test)",
    "reverse_direction": "menu 4 -> 1 (Powered response test)",
    "stop_reliable": "menu 4 -> 1 (Powered response test)",
    "forward_speed": "menu 4 -> 4 (Measure speeds), run it twice",
    "reverse_speed": "menu 4 -> 4 (Measure speeds), run it twice",
    "eject_angle": "menu 4 -> 5 (Measure ejection angle)",
    "camera_signatures": "menu 3 -> 1 / 2 (learn red / yellow)",
    "camera_green_signature": "menu 3 -> 3 (check / re-learn green)",
    "camera_motion": "menu 3 -> 4 (pushing direction)",
    "camera_full_visibility": "menu 3 -> 5 (live full-visibility check)",
}
VALUE_FIX = {
    "forward_deg_per_s": "menu 4 -> 4", "reverse_deg_per_s": "menu 4 -> 4",
    "forward_overrun_deg": "menu 4 -> 4", "reverse_overrun_deg": "menu 4 -> 4",
    "eject_angle_deg": "menu 4 -> 5", "red_signature": "menu 3 -> 1",
    "yellow_signature": "menu 3 -> 2", "green_signature": "menu 3 -> 3",
    "motion_axis": "menu 3 -> 4", "motion_direction": "menu 3 -> 4",
}

DEFAULT_STATE = {
    "home_verified": False,
    "estimate_valid": False,
    "angle_lo_deg": 0.0,
    "angle_nominal_deg": 0.0,
    "angle_hi_deg": 0.0,
    "motion_in_progress": False,
    "fault": None,
    "updated": None,
}

# Settings removed in schema 2 (they must never override the duty-cycle values).
LEGACY_MOTOR_KEYS = ("neutral_us", "forward_us", "reverse_us", "step_us",
                     "max_offset_from_neutral_us", "calibration_max_run_s")

# Checklist items invalidated by the motor-control change (they were done with µs settings).
MOTOR_ITEMS_INVALIDATED = ("pwm_channel", "neutral_stops_motor", "forward_direction",
                           "reverse_direction", "stop_reliable", "forward_speed",
                           "reverse_speed", "eject_angle")
# Checklist items that claim an instrument measurement the team says it could not make.
INSTRUMENT_ITEMS_RESET = ("pwm_waveform", "motor_battery_voltage")


def timestamp():
    return datetime.now().isoformat(timespec="seconds")


def _deep_merge(defaults, loaded):
    out = copy.deepcopy(defaults)
    for key, value in (loaded or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _deep_merge(out[key], value)
        else:
            out[key] = value
    return out


def _atomic_write_json(path, data):
    directory = os.path.dirname(os.path.abspath(path)) or "."
    fd, tmp = tempfile.mkstemp(prefix=".tmp_", dir=directory)
    try:
        with os.fdopen(fd, "w") as handle:
            json.dump(data, handle, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


def migrate(loaded):
    """
    Bring an older config dict up to SCHEMA_VERSION.
    Returns (new_dict, notes). notes is empty if nothing changed.
    Preserves: I2C bus/address, camera calibration (signatures, motion axis/direction,
    thresholds), navigation topics, max_extension_deg and other policy values.
    """
    data = copy.deepcopy(loaded)
    notes = []
    version = data.get("schema_version", 1)
    motor = data.setdefault("motor", {})
    legacy_present = [k for k in LEGACY_MOTOR_KEYS if k in motor]
    if version >= SCHEMA_VERSION and not legacy_present:
        return data, notes
    if version < 2 or legacy_present:
        _migrate_to_v2(data, notes)
    # ---- schema 3: team-trained signature defaults ------------------------
    cam = data.setdefault("camera", {})
    for key, value in CONFIRMED_SIGNATURES.items():
        if cam.get(key) is None:
            cam[key] = value
            notes.append("camera.%s set to team-trained default %d (re-learn in menu 3 if needed)"
                         % (key, value))
        elif cam[key] != value:
            notes.append("camera.%s kept at your calibrated %r (team default would be %d)"
                         % (key, cam[key], value))
    data["schema_version"] = SCHEMA_VERSION
    data.setdefault("_notes", {})["migration"] = "migrated to schema %d on %s" % (
        SCHEMA_VERSION, timestamp())
    return data, notes


def _migrate_to_v2(data, notes):
    """Schema 1 -> 2: microseconds -> raw duty; reset what depended on the old commands."""
    motor = data.setdefault("motor", {})
    # ---- motor: microseconds -> raw duty ---------------------------------
    for key in LEGACY_MOTOR_KEYS:
        if key in motor:
            notes.append("removed old setting motor.%s = %r (replaced by raw duty values)"
                         % (key, motor.pop(key)))
    for key, value in CONFIRMED_MOTOR.items():
        if motor.get(key) != value:
            notes.append("motor.%s set to team-confirmed %r (%s)" % (
                key, value, "new setting" if motor.get(key) is None else "was %r" % motor.get(key)))
        motor[key] = value
    motor.setdefault("duty_step", 16)
    motor.setdefault("max_duty_offset", 800)
    if motor.get("jog_duration_s", 0.3) < 1.0:
        notes.append("motor.jog_duration_s raised from %r to 1.0 s (0.3 s jogs were too short "
                     "to see reliable motion)" % motor.get("jog_duration_s"))
        motor["jog_duration_s"] = 1.0
    motor.setdefault("max_move_duration_s", 60.0)
    # Speeds/overruns/ejection were measured with the old command values -> re-measure.
    for key in ("forward_deg_per_s", "reverse_deg_per_s", "forward_overrun_deg",
                "reverse_overrun_deg", "stop_latency_s", "eject_angle_deg"):
        if motor.get(key) is not None:
            notes.append("motor.%s cleared (%r) - must be re-measured with the new duty values"
                         % (key, motor[key]))
        motor[key] = None
    motor["forward_speed_trials"] = []
    motor["reverse_speed_trials"] = []
    if motor.get("auto_retract_enabled") or motor.get("retraction_validated"):
        notes.append("automatic retraction disabled and un-validated (depends on reverse speed)")
    motor["auto_retract_enabled"] = False
    motor["retraction_validated"] = False

    # ---- camera: add green, keep everything else ---------------------------
    cam = data.setdefault("camera", {})
    kept = ["%s=%r" % (k, cam.get(k)) for k in ("red_signature", "yellow_signature",
                                                 "motion_axis", "motion_direction")]
    notes.append("camera calibration preserved: " + ", ".join(kept))

    # ---- verification checklist --------------------------------------------
    ver = data.setdefault("verification", {})
    for item in MOTOR_ITEMS_INVALIDATED:
        if item in ver:
            notes.append("checklist '%s' reset (done with the old microsecond settings)" % item)
        ver.pop(item, None)
    for item in INSTRUMENT_ITEMS_RESET:
        if item in ver:
            notes.append("checklist '%s' reset: no oscilloscope / multimeter was available, so it "
                         "cannot count as a measurement. Re-answer it in menu 1 (you may waive it)." % item)
        ver.pop(item, None)
    for item in list(ver):
        if item not in VERIFICATION_ITEMS:
            ver.pop(item)


class ConfigManager:
    def __init__(self, path=CONFIG_PATH, autosave=True):
        self.path = path
        self.autosave = autosave
        self.migration_notes = []
        self.data = self._load()

    def _load(self):
        if not os.path.exists(self.path):
            data = copy.deepcopy(DEFAULT_CONFIG)
            if self.autosave:
                _atomic_write_json(self.path, data)
            return data
        with open(self.path) as handle:
            try:
                loaded = json.load(handle)
            except ValueError as exc:
                raise RuntimeError("config.json is not valid JSON (%s). Restore config.json.v1-backup "
                                   "or delete config.json to start from defaults." % exc)
        migrated, notes = migrate(loaded)
        if notes:
            self.migration_notes = notes
            if self.autosave:
                backup = self.path + ".v%d-backup" % loaded.get("schema_version", 1)
                if not os.path.exists(backup):
                    shutil.copy2(self.path, backup)
        data = _deep_merge(DEFAULT_CONFIG, migrated)
        if notes and self.autosave:
            _atomic_write_json(self.path, data)
        return data

    def save(self):
        if self.autosave:
            _atomic_write_json(self.path, self.data)

    @property
    def motor(self):
        return self.data["motor"]

    @property
    def camera(self):
        return self.data["camera"]

    @property
    def navigation(self):
        return self.data["navigation"]

    def set(self, section, key, value, save=True):
        self.data[section][key] = value
        if save:
            self.save()

    def mark(self, item, ok, note="", waived=False, save=True):
        if item not in VERIFICATION_ITEMS:
            raise KeyError("unknown verification item %s" % item)
        self.data["verification"][item] = {"ok": bool(ok), "waived": bool(waived),
                                           "when": timestamp(), "note": note}
        if save:
            self.save()

    def unmark(self, items, note, save=True):
        for item in items:
            if self.is_verified(item):
                self.mark(item, False, note, save=False)
        if save:
            self.save()

    def is_verified(self, item):
        entry = self.data["verification"].get(item)
        return bool(entry and (entry.get("ok") or entry.get("waived")))

    def missing(self, activity):
        """Each blocking problem as text, with the menu that fixes it."""
        problems = []
        for item in REQUIREMENTS.get(activity, []):
            if not self.is_verified(item):
                problems.append("%s - not done -> %s" % (VERIFICATION_ITEMS[item], FIX_MENU[item]))
        for section, key in REQUIRED_VALUES.get(activity, []):
            if self.data[section].get(key) is None:
                problems.append("%s.%s not measured yet -> %s" % (section, key, VALUE_FIX.get(key, "")))
        problems.extend(self._sanity_problems(activity))
        return problems

    def waived_items(self):
        return [i for i, e in self.data["verification"].items() if e.get("waived") and not e.get("ok")]

    def duty_problems(self):
        m = self.motor
        out = []
        n, f, r = m["neutral_duty"], m["forward_duty"], m["reverse_duty"]
        for name, v in (("neutral_duty", n), ("forward_duty", f), ("reverse_duty", r)):
            if not isinstance(v, int) or not 16 <= v <= 65519:
                out.append("motor.%s=%r must be an integer between 16 and 65519" % (name, v))
        if out:
            return out
        for name, v in (("forward_duty", f), ("reverse_duty", r)):
            if abs(v - n) > m["max_duty_offset"]:
                out.append("motor.%s=%d is more than max_duty_offset=%d from neutral %d"
                           % (name, v, m["max_duty_offset"], n))
            if v >> 4 == n >> 4:
                out.append("motor.%s=%d is the same 12-bit register value as neutral (%d)"
                           % (name, v, (n >> 4) << 4))
        if (f - n) * (r - n) >= 0:
            out.append("forward_duty and reverse_duty must be on opposite sides of neutral_duty")
        return out

    def _sanity_problems(self, activity):
        out = list(self.duty_problems())
        m, c = self.motor, self.camera
        if activity in ("timed_motion", "single_block", "delivery"):
            for key in ("forward_deg_per_s", "reverse_deg_per_s"):
                if m[key] is not None and m[key] <= 0:
                    out.append("motor.%s must be positive" % key)
        sigs = [c.get("%s_signature" % col) for col in BLOCK_COLORS]
        known = [s for s in sigs if s is not None]
        if len(known) != len(set(known)):
            out.append("two colours share the same Pixy2 signature (%s) -> menu 3" % sigs)
        if activity == "delivery" and m["eject_angle_deg"] is not None:
            limit = m["max_extension_deg"] - m["extension_safety_margin_deg"]
            if m["eject_angle_deg"] > limit:
                out.append("eject angle %.1f deg exceeds the forward travel limit %.1f deg -> menu 4 -> 5"
                           % (m["eject_angle_deg"], limit))
        return out

    def reset_section(self, section):
        if section == "all":
            self.data = copy.deepcopy(DEFAULT_CONFIG)
        elif section == "verification":
            self.data["verification"] = {}
        else:
            self.data[section] = copy.deepcopy(DEFAULT_CONFIG[section])
        self.save()

    def summary_lines(self):
        lines = ["Configuration file: %s (schema %s)" % (self.path, self.data.get("schema_version")), ""]
        for section in ("motor", "camera", "navigation"):
            lines.append("[%s]" % section)
            for key, value in self.data[section].items():
                lines.append("  %-30s %s" % (key, value))
            lines.append("")
        lines.append("[verification checklist]")
        for item, text in VERIFICATION_ITEMS.items():
            entry = self.data["verification"].get(item)
            if not entry:
                status = "NOT DONE"
            elif entry.get("ok"):
                status = "OK      (%s)" % entry.get("when")
            elif entry.get("waived"):
                status = "WAIVED  (%s)" % entry.get("when")
            else:
                status = "FAILED  (%s)" % entry.get("when")
            lines.append("  %-24s %-32s %s" % (item, status, text))
        return lines


class StateStore:
    def __init__(self, path=STATE_PATH, autosave=True):
        self.path = path
        self.autosave = autosave
        self.data = copy.deepcopy(DEFAULT_STATE)
        if os.path.exists(path):
            try:
                with open(path) as handle:
                    self.data.update(json.load(handle))
            except ValueError:
                self.data["fault"] = "piston_state.json was unreadable; position unknown"
                self.data["home_verified"] = False
                self.data["estimate_valid"] = False
        if self.data.get("motion_in_progress"):
            self.data["motion_in_progress"] = False
            self.data["home_verified"] = False
            self.data["estimate_valid"] = False
            if not self.data.get("fault"):
                self.data["fault"] = ("Program stopped while the motor was moving; piston "
                                      "position is uncertain. Verify home before moving.")
            self.save()

    def save(self):
        self.data["updated"] = timestamp()
        if self.autosave:
            _atomic_write_json(self.path, self.data)

    def update(self, **values):
        self.data.update(values)
        self.save()


if __name__ == "__main__":
    # Dry run: show what loading (and migrating) config.json would do, without saving.
    path = sys.argv[1] if len(sys.argv) > 1 else CONFIG_PATH
    cm = ConfigManager(path=path, autosave=False)
    if cm.migration_notes:
        print("Migration that will be applied on the next program start:")
        for note in cm.migration_notes:
            print("  - " + note)
    else:
        print("config.json is already schema %d; no migration needed." % SCHEMA_VERSION)
    print()
    print("\n".join(cm.summary_lines()))
