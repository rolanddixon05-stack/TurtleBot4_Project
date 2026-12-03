"""
motor_controller.py - PCA9685 -> MC29 -> VEX 393 piston motor, using RAW duty-cycle values.

The program writes exactly what worked by hand:

    pca = PCA9685(busio.I2C(board.SCL, board.SDA), address=0x40)
    pca.frequency = 50
    pca.channels[12].duty_cycle = 5600   # forward  (piston extends)
    pca.channels[12].duty_cycle = 5780   # neutral  (stop)
    pca.channels[12].duty_cycle = 6100   # reverse  (piston retracts)

No microsecond conversion is used anywhere for motor commands. The chip is 12-bit,
so the Adafruit library stores duty >> 4 and reads back (duty >> 4) << 4
(5780 -> 5776). That readback is SOFTWARE ONLY: it proves the register holds the
value, not that the motor physically did anything.

Contents
  KeyWatcher / NullKeys      non-blocking keys
  AdafruitPCA9685Driver      real driver (same calls as the manual commands)
  SimPWMDriver               emulates the Adafruit library for tests
  PistonEstimate             time-based axle angle with bounds (no encoder)
  MotorController            arming, start/stop, travel limits, fault latch
  HomeSwitch                 optional future limit switch
  interactive routines       diagnostics, calibration, manual control, retraction
"""

import os
import select
import statistics
import sys
import time

FORWARD = "forward"   # clockwise, piston extends (right)
REVERSE = "reverse"   # counter-clockwise, piston retracts (left)


class MotorFault(Exception):
    pass


class PWMDriverError(Exception):
    pass


def register_readback(duty):
    """What adafruit_pca9685 reads back after `duty_cycle = duty` (12-bit chip)."""
    duty = int(duty)
    if duty >= 0xFFFF:
        return 0xFFFF
    if duty < 0x10:
        return 0
    return (duty >> 4) << 4


# ==========================================================================
# Keyboard
# ==========================================================================
class KeyWatcher:
    """cbreak-mode single key reader; Ctrl+C still raises KeyboardInterrupt."""

    def __init__(self, enabled=None):
        self.enabled = sys.stdin.isatty() if enabled is None else enabled
        self._old = None
        self._fd = None

    def __enter__(self):
        if self.enabled:
            import termios
            import tty
            self._fd = sys.stdin.fileno()
            self._old = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)
        return self

    def __exit__(self, *exc):
        self._restore()
        return False

    def _restore(self):
        if self.enabled and self._old is not None:
            import termios
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)

    def poll(self):
        if not self.enabled:
            return None
        ready, _, _ = select.select([self._fd], [], [], 0)
        if ready:
            return os.read(self._fd, 1).decode(errors="ignore").lower()
        return None

    def drain(self):
        while self.poll() is not None:
            pass

    class _Suspend:
        def __init__(self, watcher):
            self.w = watcher

        def __enter__(self):
            self.w._restore()

        def __exit__(self, *exc):
            if self.w.enabled and self.w._old is not None:
                import tty
                tty.setcbreak(self.w._fd)
            return False

    def suspended(self):
        return KeyWatcher._Suspend(self)


class NullKeys:
    def poll(self):
        return None

    def drain(self):
        pass


# ==========================================================================
# Drivers
# ==========================================================================
class AdafruitPCA9685Driver:
    """
    Same library calls as the working manual commands. The channel is passed on
    every write, so changing the channel in the settings menu takes effect
    immediately (the old version bound the channel once at startup).
    """

    def __init__(self, bus, address):
        try:
            from adafruit_pca9685 import PCA9685
        except ImportError as exc:
            raise PWMDriverError("adafruit_pca9685 is not importable (%s). Run: "
                                 "source ~/motor_env/bin/activate" % exc)
        try:
            if bus == 1:
                import board
                import busio
                i2c = busio.I2C(board.SCL, board.SDA)      # exactly as in the manual test
            else:
                from adafruit_extended_bus import ExtendedI2C
                i2c = ExtendedI2C(bus)
        except Exception as exc:
            raise PWMDriverError("Could not open I2C bus %d: %s" % (bus, exc))
        try:
            self._i2c = i2c
            self.pca = PCA9685(i2c, address=address)
        except Exception as exc:
            raise PWMDriverError("PCA9685 not answering at 0x%02X on bus %d: %s" % (address, bus, exc))

    def set_frequency(self, hz):
        self.pca.frequency = hz
        return float(self.pca.frequency)

    def write_duty(self, channel, duty):
        self.pca.channels[int(channel)].duty_cycle = int(duty)

    def read_duty(self, channel):
        return int(self.pca.channels[int(channel)].duty_cycle)

    def close(self):
        # No reset/sleep: the chip keeps outputting the last value written (neutral).
        try:
            self._i2c.deinit()
        except Exception:
            pass


class SimPWMDriver:
    """Emulates adafruit_pca9685 register behaviour for tests."""

    FREQ_READBACK = 50.028816598360656

    def __init__(self, clock=time.monotonic, fail_writes=False):
        self.clock = clock
        self.regs = {}
        self.writes = []            # (time, channel, requested duty)
        self.fail_writes = fail_writes
        self.listeners = []
        self.frequency = None

    def set_frequency(self, hz):
        self.frequency = hz
        return self.FREQ_READBACK if abs(hz - 50.0) < 0.5 else float(hz)

    def write_duty(self, channel, duty):
        if self.fail_writes:
            raise OSError("simulated I2C failure")
        self.regs[channel] = register_readback(duty)
        self.writes.append((self.clock(), channel, int(duty)))
        for fn in self.listeners:
            fn(channel, int(duty))

    def read_duty(self, channel):
        return self.regs.get(channel, 0)

    def close(self):
        pass


# ==========================================================================
# Position estimate
# ==========================================================================
class PistonEstimate:
    def __init__(self, lo=0.0, nominal=0.0, hi=0.0):
        self.lo, self.nominal, self.hi = float(lo), float(nominal), float(hi)

    def advance(self, direction, dt, speed, unc):
        if direction == FORWARD:
            self.nominal += speed * dt
            self.lo += speed * (1 - unc) * dt
            self.hi += speed * (1 + unc) * dt
        else:
            self.nominal -= speed * dt
            self.hi -= speed * (1 - unc) * dt
            self.lo -= speed * (1 + unc) * dt

    def add_overrun(self, direction, overrun):
        if direction == FORWARD:
            self.hi += overrun
            self.nominal += overrun / 2.0
        else:
            self.lo -= overrun
            self.nominal -= overrun / 2.0

    @property
    def spread(self):
        return self.hi - self.lo

    def text(self):
        return "estimated axle angle %.1f deg (bounds %.1f .. %.1f)" % (self.nominal, self.lo, self.hi)


class HomeSwitch:
    def __init__(self, cfg):
        self.enabled = bool(cfg.get("enabled")) and cfg.get("gpio_pin") is not None
        self.error = None
        self._button = None
        if self.enabled:
            try:
                from gpiozero import Button
                self._button = Button(int(cfg["gpio_pin"]), pull_up=bool(cfg.get("active_low", True)))
            except Exception as exc:
                self.enabled = False
                self.error = "home switch unavailable: %s" % exc

    def at_home(self):
        if not self.enabled:
            return None
        return bool(self._button.is_pressed)


# ==========================================================================
# Motor controller
# ==========================================================================
class MotorController:
    def __init__(self, cfgm, state, driver=None, clock=time.monotonic, sleep=time.sleep, log=print):
        self.cfgm = cfgm
        self.state = state
        self.driver = driver
        self.clock = clock
        self.sleep = sleep
        self.log = log
        self.actual_hz = None
        self.direction = None
        self.track_estimate = False
        self.run_start = None
        self.last_update = None
        self.max_run_s = None
        self.last_stop_time = -1e9
        self.last_direction = None
        self.armed_level = None
        self.last_neutral_ok = None       # result of the most recent neutral write
        self.last_neutral_readback = None
        self.events = []
        s = state.data
        self.est = PistonEstimate(s["angle_lo_deg"], s["angle_nominal_deg"], s["angle_hi_deg"])

    @property
    def cfg(self):
        return self.cfgm.motor

    @property
    def channel(self):
        return int(self.cfg["channel"])

    @property
    def fault(self):
        return self.state.data.get("fault")

    @property
    def estimate_valid(self):
        return bool(self.state.data.get("estimate_valid"))

    @property
    def home_verified(self):
        return bool(self.state.data.get("home_verified"))

    def duty_for(self, direction):
        return self.cfg["forward_duty"] if direction == FORWARD else self.cfg["reverse_duty"]

    def speed(self, direction):
        return self.cfg["forward_deg_per_s" if direction == FORWARD else "reverse_deg_per_s"]

    def overrun(self, direction):
        return self.cfg["forward_overrun_deg" if direction == FORWARD else "reverse_overrun_deg"] or 0.0

    def uncertainty(self, direction):
        base = self.cfg["speed_uncertainty_fraction"]
        trials = self.cfg["forward_speed_trials" if direction == FORWARD else "reverse_speed_trials"]
        if len(trials) >= 2:
            mean = statistics.mean(trials)
            if mean > 0:
                base = max(base, (max(trials) - min(trials)) / mean)
        return min(base, 0.9)

    @property
    def forward_limit(self):
        return self.cfg["max_extension_deg"] - self.cfg["extension_safety_margin_deg"]

    @property
    def reverse_limit(self):
        return -self.cfg["reverse_past_home_margin_deg"]

    # ---- connection ----------------------------------------------------
    def connect(self):
        """Open the PCA9685, set the frequency, then write NEUTRAL. Never writes anything else."""
        m = self.cfg
        if self.driver is None:
            self.driver = AdafruitPCA9685Driver(m["i2c_bus"], m["i2c_address"])
        self.actual_hz = self.driver.set_frequency(m["target_frequency_hz"])
        if abs(self.actual_hz - m["target_frequency_hz"]) > 1.0:
            raise PWMDriverError("frequency readback %.3f Hz is not near %.1f Hz" % (
                self.actual_hz, m["target_frequency_hz"]))
        if not self.write_neutral():
            raise PWMDriverError("could not write the neutral duty %d to channel %d"
                                 % (m["neutral_duty"], self.channel))
        return self.actual_hz

    @property
    def connected(self):
        return self.driver is not None and self.actual_hz is not None

    def _write(self, duty, attempts=3):
        for _ in range(attempts):
            try:
                self.driver.write_duty(self.channel, duty)
                return True
            except Exception:
                continue
        return False

    def readback(self):
        """Software register readback of the motor channel (None if unreadable)."""
        try:
            return self.driver.read_duty(self.channel)
        except Exception:
            return None

    def write_neutral(self):
        """Write neutral, then read the register back. Returns True only if both succeed."""
        ok = self._write(self.cfg["neutral_duty"])
        rb = self.readback() if ok else None
        ok = ok and rb is not None and abs(rb - self.cfg["neutral_duty"]) < 16
        self.last_neutral_ok, self.last_neutral_readback = ok, rb
        return ok

    def reconfigure_output(self, channel=None, frequency=None):
        """Neutral on the OLD channel, then switch channel/frequency, then neutral on the new one."""
        if self.connected:
            self.write_neutral()
        if channel is not None:
            self.cfg["channel"] = int(channel)
        if frequency is not None:
            self.cfg["target_frequency_hz"] = float(frequency)
        if self.driver is not None:
            self.actual_hz = self.driver.set_frequency(self.cfg["target_frequency_hz"])
            if not self.write_neutral():
                self.latch_fault("neutral could not be written after changing channel/frequency")

    # ---- arming ---------------------------------------------------------
    def arm(self, level):
        if self.fault:
            raise MotorFault("Fault latched: %s  (acknowledge it from the main menu with A)" % self.fault)
        if not self.connected:
            raise MotorFault("PCA9685 not connected")
        problems = self.cfgm.missing(level)
        if problems:
            raise MotorFault("Motor cannot be armed. Missing:\n  - " + "\n  - ".join(problems))
        self.armed_level = level

    def disarm(self):
        self.stop("disarm")
        self.armed_level = None

    def latch_fault(self, reason):
        self.stop("fault")
        if not self.state.data.get("fault"):
            self.state.update(fault=reason)
        self.armed_level = None

    def acknowledge_fault(self):
        self.state.update(fault=None)

    # ---- motion --------------------------------------------------------
    def stop(self, reason=""):
        """
        Neutral is written FIRST. Then bookkeeping, then a register readback.
        Returns False if neutral could not be written/read back - the operator must
        then use the physical cutoff. A True result means the REGISTER holds neutral;
        it does not prove the motor physically stopped.
        """
        if not self.connected:
            return True
        ok = self._write(self.cfg["neutral_duty"])
        t = self.clock()
        self.events.append((t, "stop"))
        if self.direction is not None:
            self._integrate(t)
            if self.track_estimate:
                self.est.add_overrun(self.direction, self.overrun(self.direction))
            self.last_direction = self.direction
            self.last_stop_time = t
            self.direction = None
            self._persist(motion=False)
        rb = self.readback() if ok else None
        ok = ok and rb is not None and abs(rb - self.cfg["neutral_duty"]) < 16
        self.last_neutral_ok, self.last_neutral_readback = ok, rb
        if not ok:
            self.state.update(fault="NEUTRAL COULD NOT BE WRITTEN/CONFIRMED IN THE PCA9685 REGISTER "
                                    "(readback %r) - USE THE PHYSICAL MOTOR CUTOFF NOW" % (rb,))
            self.armed_level = None
        return ok

    def start(self, direction, max_run_s=None, track_estimate=True):
        if direction not in (FORWARD, REVERSE):
            raise MotorFault("bad direction %r" % direction)
        if self.fault:
            raise MotorFault("Fault latched: %s" % self.fault)
        if self.armed_level is None:
            raise MotorFault("motor is not armed")
        problems = self.cfgm.duty_problems()
        if problems:
            raise MotorFault("duty settings invalid: " + "; ".join(problems))
        if self.direction == direction:
            return
        if self.direction is not None:
            self.stop("direction change")
        if self.last_direction and self.last_direction != direction:
            wait = self.cfg["direction_change_delay_s"] - (self.clock() - self.last_stop_time)
            if wait > 0:
                self.sleep(wait)
        cap = self.cfg["max_move_duration_s"]
        if track_estimate:
            if self.speed(direction) is None:
                raise MotorFault("%s speed not calibrated -> menu 4 -> 4" % direction)
            if not self.estimate_valid:
                raise MotorFault("position estimate is not valid - verify home first (menu 8 -> 2)")
            remaining = self.remaining_time(direction)
            if remaining <= 0:
                raise MotorFault("%s travel limit already reached (%s)" % (direction, self.est.text()))
            max_run_s = remaining if max_run_s is None else min(max_run_s, remaining)
        elif max_run_s is None:
            raise MotorFault("an untracked movement must have a time limit")
        max_run_s = min(max_run_s, cap)
        self.track_estimate = track_estimate
        if not track_estimate:
            self.state.data["estimate_valid"] = False
        self._persist(motion=True)        # persisted BEFORE energising
        if not self._write(self.duty_for(direction)):
            self.latch_fault("could not write the %s duty" % direction)
            raise MotorFault(self.fault)
        t = self.clock()
        self.events.append((t, "start_" + direction))
        self.direction = direction
        self.run_start = self.last_update = t
        self.max_run_s = max_run_s

    def remaining_time(self, direction, lookahead_s=0.0):
        v = self.speed(direction)
        u = self.uncertainty(direction)
        if direction == FORWARD:
            room = self.forward_limit - self.est.hi - self.overrun(FORWARD)
            rate = v * (1 + u)
        else:
            room = self.est.nominal - self.overrun(REVERSE) / 2.0 - self.reverse_limit
            rate = v
        return room / rate - lookahead_s

    def _integrate(self, t):
        if self.direction is None or self.last_update is None:
            return
        dt = max(0.0, t - self.last_update)
        self.last_update = t
        if self.track_estimate:
            self.est.advance(self.direction, dt, self.speed(self.direction), self.uncertainty(self.direction))

    def poll(self, lookahead_s=0.05):
        """Returns None or (code, message); code in duration/limit/uncertain. Stops first."""
        if self.direction is None:
            return None
        t = self.clock()
        direction = self.direction
        if self.track_estimate:
            self._integrate(t)
            if self.remaining_time(direction, lookahead_s) <= 0:
                self.stop("limit")
                return ("limit", "%s travel limit reached (%s)" % (direction, self.est.text()))
            if direction == FORWARD and self.est.spread > self.cfg["max_position_uncertainty_deg"]:
                self.stop("uncertain")
                self.state.update(estimate_valid=False)
                return ("uncertain", "position uncertainty %.1f deg exceeds %.1f deg - verify the "
                        "piston manually" % (self.est.spread, self.cfg["max_position_uncertainty_deg"]))
        if self.max_run_s is not None and t - self.run_start >= self.max_run_s:
            self.stop("duration")
            return ("duration", "bounded movement time completed")
        return None

    def confirm_home(self, note="operator verified"):
        self.est = PistonEstimate(0.0, 0.0, 0.0)
        self.state.update(home_verified=True, estimate_valid=True, angle_lo_deg=0.0,
                          angle_nominal_deg=0.0, angle_hi_deg=0.0, home_note=note)

    def _persist(self, motion):
        d = self.state.data
        d["motion_in_progress"] = motion
        d["angle_lo_deg"] = round(self.est.lo, 3)
        d["angle_nominal_deg"] = round(self.est.nominal, 3)
        d["angle_hi_deg"] = round(self.est.hi, 3)
        if motion:
            d["home_verified"] = False
        self.state.save()

    def shutdown(self):
        ok = self.stop("shutdown")
        if self.driver is not None:
            try:
                self.driver.close()
            except Exception:
                pass
        return ok

    def neutral_report(self):
        """Human-readable result of the last neutral write (software only)."""
        if self.last_neutral_ok:
            return ("Neutral %d written to channel %d: register reads back %s. (Software only - "
                    "LOOK at the motor to confirm it physically stopped.)"
                    % (self.cfg["neutral_duty"], self.channel, self.last_neutral_readback))
        return ("NEUTRAL WRITE NOT CONFIRMED (readback %r). USE THE PHYSICAL CUTOFF."
                % (self.last_neutral_readback,))


# ==========================================================================
# Pure helper for calibration (unit-tested)
# ==========================================================================
def nudge_duty(cfg, direction, faster):
    """
    Return (new_duty, message) for one adjustment step of the forward or reverse duty.
    'Faster' moves AWAY from neutral, 'slower' moves TOWARD neutral, whichever side of
    neutral the value is on (forward may be below neutral). Never reaches neutral's
    12-bit register value and never exceeds max_duty_offset.
    """
    key = "forward_duty" if direction == FORWARD else "reverse_duty"
    n, cur, step = cfg["neutral_duty"], cfg[key], int(cfg["duty_step"])
    side = 1 if cur > n else -1
    new = cur + side * step if faster else cur - side * step
    if abs(new - n) > cfg["max_duty_offset"]:
        return cur, "refused: %d would be more than %d from neutral %d" % (new, cfg["max_duty_offset"], n)
    if (new - n) * side <= 0 or new >> 4 == n >> 4:
        return cur, "refused: %d would reach neutral's register value (%d)" % (new, register_readback(n))
    return new, "%s duty %d -> %d (register %d)" % (direction, cur, new, register_readback(new))


# ==========================================================================
# Interactive helpers
# ==========================================================================
def ask_yes_no(prompt, default=None):
    while True:
        suffix = " [y/n] " if default is None else (" [Y/n] " if default else " [y/N] ")
        answer = input(prompt + suffix).strip().lower()
        if not answer and default is not None:
            return default
        if answer in ("y", "yes"):
            return True
        if answer in ("n", "no"):
            return False
        print("  Please answer y or n.")


def ask_float(prompt, default=None, minimum=None, maximum=None):
    while True:
        text = input("%s%s: " % (prompt, "" if default is None else " [%s]" % default)).strip()
        if not text and default is not None:
            return float(default)
        try:
            value = float(text)
        except ValueError:
            print("  Please enter a number.")
            continue
        if (minimum is not None and value < minimum) or (maximum is not None and value > maximum):
            print("  Must be between %s and %s." % (minimum, maximum))
            continue
        return value


def run_bounded(motor, direction, keys, max_run_s=None, track_estimate=True, stop_keys=" sq",
                abort_check=None, tick=0.005):
    """One bounded movement; ALWAYS ends with neutral written (also on exceptions)."""
    motor.start(direction, max_run_s=max_run_s, track_estimate=track_estimate)
    t0 = motor.clock()
    try:
        while True:
            key = keys.poll()
            if key is not None and key in stop_keys:
                motor.stop("key")
                return "key", "stopped by key %r" % key, motor.clock() - t0
            result = motor.poll()
            if result:
                return result[0], result[1], motor.clock() - t0
            if abort_check is not None:
                reason = abort_check()
                if reason:
                    motor.stop("abort")
                    return "abort", reason, motor.clock() - t0
            motor.sleep(tick)
    except BaseException:
        motor.stop("exception")
        raise
    finally:
        if motor.direction is not None:
            motor.stop("bounded movement end")


def timed_retract(motor, keys, home_switch=None, abort_check=None):
    """Reverse only as far as the estimate says the piston extended. Never blind."""
    if not motor.estimate_valid:
        raise MotorFault("Position estimate is not valid, so automatic retraction is refused. Use "
                         "short manual 'r' jogs (menu 5) and confirm home (menu 8 -> 2).")
    if motor.speed(REVERSE) is None:
        raise MotorFault("Reverse speed not calibrated (menu 4 -> 4).")
    if motor.est.nominal <= 0.5:
        return "already_home", "estimate already at home"
    duration = motor.est.nominal / motor.speed(REVERSE)

    def check():
        if home_switch is not None and home_switch.enabled and home_switch.at_home():
            return "home switch pressed"
        return abort_check() if abort_check else None
    code, msg, _ = run_bounded(motor, REVERSE, keys, max_run_s=duration, abort_check=check)
    return code, msg


def verify_home_interactive(motor, home_switch=None):
    print("  " + motor.est.text())
    if home_switch is not None and home_switch.enabled and home_switch.at_home():
        motor.confirm_home("home switch")
        print("  Home switch reports the piston at home. Position estimate reset.")
        return True
    if ask_yes_no("  Look at the mechanism. Is the piston FULLY RETRACTED at its home position?"):
        motor.confirm_home()
        print("  Home verified. Position estimate reset to 0.")
        return True
    print("  Not at home. Use short 'r' jogs in menu 5 and verify again (menu 8 -> 2).")
    return False


def describe_move(motor, direction, duration):
    duty = motor.duty_for(direction)
    print("    Requested %s (%s): duty %d on channel %d (register value %d), up to %.2f s. "
          "SPACE/s stops." % (direction.upper(), "clockwise, extend" if direction == FORWARD
                              else "counter-clockwise, retract", duty, motor.channel,
                              register_readback(duty), duration))


def report_after_move(motor, code, msg, elapsed):
    print("    Moved %.2f s, ended by: %s." % (elapsed, msg))
    print("    " + motor.neutral_report())


# ==========================================================================
# Menu 1: hardware diagnostics (motor battery DISCONNECTED)
# ==========================================================================
def run_hardware_diagnostics(cfgm, motor):
    m = cfgm.motor
    print("\n=== HARDWARE DIAGNOSTICS (software + wiring checklist) ===")
    print("The external motor battery must be DISCONNECTED (or the physical cutoff OFF).")
    if not ask_yes_no("Is the motor battery disconnected right now?"):
        print("Disconnect it, then run diagnostics again.")
        return
    try:
        if not motor.connected:
            motor.connect()
        cfgm.mark("i2c_communication", True, "PCA9685 at bus %d addr 0x%02X" % (m["i2c_bus"], m["i2c_address"]))
        print("[OK] PCA9685 communicating on bus %d at 0x%02X" % (m["i2c_bus"], m["i2c_address"]))
    except Exception as exc:
        cfgm.mark("i2c_communication", False, str(exc))
        print("[FAIL] %s\nCheck: i2cdetect -y 1 shows 40; wiring; venv active." % exc)
        return
    hz = motor.actual_hz
    ok = abs(hz - m["target_frequency_hz"]) <= 1.0
    cfgm.mark("pwm_frequency_software", ok, "readback %.6f Hz" % hz)
    print("[%s] Frequency readback %.6f Hz (target %.1f Hz). This number is calculated by the library "
          "from the prescaler; it is not a measurement." % ("OK" if ok else "FAIL", hz, m["target_frequency_hz"]))
    print("\nDuty values on channel %d (Adafruit 16-bit units; chip keeps duty >> 4):" % motor.channel)
    for name in ("forward_duty", "neutral_duty", "reverse_duty"):
        print("  %-13s requested %5d -> register %5d" % (name, m[name], register_readback(m[name])))
    problems = cfgm.duty_problems()
    for p in problems:
        print("  [PROBLEM] " + p)
    print("  Neutral written now: " + motor.neutral_report())
    if ask_yes_no("\nOutput each duty value in turn (battery disconnected) so you can probe the pin?",
                  default=False):
        for name in ("forward_duty", "neutral_duty", "reverse_duty"):
            motor._write(m[name])
            input("  Now outputting %s = %d (register reads %s). Press Enter..." % (
                name, m[name], motor.readback()))
        motor.write_neutral()
        print("  " + motor.neutral_report())
    print("\nChecklist. Answer only for what you actually did.")
    ans = input("  PWM signal measured with an oscilloscope/logic analyser?\n"
                "  y = measured and correct / n = not correct / w = no instrument (waive): ").strip().lower()
    if ans == "y":
        cfgm.mark("pwm_waveform", True, "measured")
    elif ans == "w":
        cfgm.mark("pwm_waveform", False, "WAIVED - no instrument; waveform never measured", waived=True)
    else:
        cfgm.mark("pwm_waveform", False, "not verified")
    cfgm.mark("mc29_signal_spec", ask_yes_no(
        "  MC29 3-wire cable plugged into channel %d with the correct pin order (GND / V+ / PWM)?" % motor.channel))
    cfgm.mark("common_ground", ask_yes_no(
        "  PCA9685 GND, MC29 ground and motor battery negative connected (checked by inspection or meter)?"))
    ans = input("  Motor battery voltage: type the MEASURED voltage, or 'w' if you have no multimeter: ").strip().lower()
    if ans == "w":
        nominal = ask_float("  Nominal pack voltage printed on the battery (V)", 5.0, 0, 20)
        if nominal > 6.0:
            cfgm.mark("motor_battery_voltage", False, "nominal %.1f V exceeds 6 V" % nominal)
            print("  [FAIL] The nominal voltage already exceeds the 6 V V+ rating.")
        else:
            cfgm.mark("motor_battery_voltage", False, "WAIVED - not measured; nominal %.1f V" % nominal, waived=True)
            print("  WAIVED. A fully charged pack can sit above its nominal voltage; measure it when you can.")
    else:
        try:
            volts = float(ans)
            via = ask_yes_no("  Does motor current flow through the PCA9685 V+ terminal?")
            ok = not (via and volts > 6.0)
            cfgm.mark("motor_battery_voltage", ok, "%.2f V measured, via V+: %s" % (volts, via))
            if not ok:
                print("  [FAIL] %.2f V exceeds the PCA9685 V+ rating of 6 V." % volts)
        except ValueError:
            cfgm.mark("motor_battery_voltage", False, "no valid answer")
    cfgm.mark("physical_cutoff", ask_yes_no(
        "  Physical motor power cutoff installed within reach and tested?"))
    missing = cfgm.missing("powered_calibration")
    print("\nDiagnostics saved.")
    if missing:
        print("Powered movement still LOCKED:\n  - " + "\n  - ".join(missing))
    else:
        print("Wiring checklist complete. Next: menu 4 -> 1 with the battery connected.")
    if cfgm.waived_items():
        print("WAIVED (not measured): %s. Keep tests short and the cutoff in your hand." % ", ".join(cfgm.waived_items()))


# ==========================================================================
# Menu 4: motor calibration
# ==========================================================================
def _powered_preamble(cfgm, motor, level, linkage):
    print("\nPowered test. Keep one hand on the physical motor cutoff.")
    if linkage == "disengaged":
        print("For this test the piston linkage should be DISENGAGED so the axle turns freely.")
        ok = ask_yes_no("Battery connected, linkage disengaged, robot stationary, you are at the cutoff?")
    else:
        print("For this test the linkage must be ENGAGED and the platform EMPTY.")
        ok = ask_yes_no("Battery connected, linkage engaged, platform empty, robot stationary, you are at the cutoff?")
    if not ok:
        return False
    try:
        motor.arm(level)
    except MotorFault as exc:
        print(str(exc))
        return False
    return True


def _jog(motor, direction, duration, track=False):
    describe_move(motor, direction, duration)
    with KeyWatcher() as keys:
        code, msg, elapsed = run_bounded(motor, direction, keys, max_run_s=duration, track_estimate=track)
    report_after_move(motor, code, msg, elapsed)
    return code, msg, elapsed


def calib_powered_response(cfgm, motor):
    m = cfgm.motor
    if not _powered_preamble(cfgm, motor, "powered_calibration", "disengaged"):
        return
    try:
        print("\n[1/5] NEUTRAL for 3 seconds.")
        motor.stop("neutral test")
        print("    " + motor.neutral_report())
        motor.sleep(3.0)
        ok = ask_yes_no("  Did the motor stay physically still?")
        cfgm.mark("neutral_stops_motor", ok)
        if not ok:
            print("  STOP. Cut motor power. Adjust neutral_duty in settings (4 -> 6) one step (16) at a time.")
            return
        print("\n[2/5] FORWARD jog.")
        _jog(motor, FORWARD, m["jog_duration_s"])
        ans = input("  Axle turned CLOCKWISE (piston would extend)? y = yes, o = opposite direction, "
                    "x = did not move: ").strip().lower()
        if ans == "o":
            if ask_yes_no("  Swap the forward and reverse duty values (%d <-> %d)?" % (
                    m["forward_duty"], m["reverse_duty"])):
                m["forward_duty"], m["reverse_duty"] = m["reverse_duty"], m["forward_duty"]
                cfgm.save()
                print("  Swapped exactly (forward %d, reverse %d). Run this test again." % (
                    m["forward_duty"], m["reverse_duty"]))
            cfgm.mark("forward_direction", False, "opposite direction observed")
            return
        if ans != "y":
            cfgm.mark("forward_direction", False, "no movement")
            print("  No movement: in 4 -> 2 press + (faster) one step at a time, or raise jog_duration_s.")
            return
        cfgm.mark("forward_direction", True, "duty %d" % m["forward_duty"])
        cfgm.mark("pwm_channel", True, "motor responded on channel %d" % motor.channel)
        print("\n[3/5] REVERSE jog.")
        _jog(motor, REVERSE, m["jog_duration_s"])
        ok = ask_yes_no("  Axle turned COUNTER-CLOCKWISE (piston would retract)?")
        cfgm.mark("reverse_direction", ok, "duty %d" % m["reverse_duty"])
        if not ok:
            print("  Adjust with 4 -> 3.")
            return
        print("\n[4/5] STOP TEST: press Enter, then SPACE whenever you like (auto-stop after 2 s).")
        input("  Press Enter to start...")
        describe_move(motor, FORWARD, 2.0)
        latency = None
        with KeyWatcher() as keys:
            keys.drain()
            motor.start(FORWARD, max_run_s=2.0, track_estimate=False)
            try:
                while True:
                    if keys.poll() in (" ", "s", "q"):
                        t_key = motor.clock()
                        motor.stop("key")
                        latency = motor.clock() - t_key
                        break
                    if motor.poll():
                        break
                    motor.sleep(0.003)
            finally:
                motor.stop("stop test end")
        print("    " + motor.neutral_report())
        if latency is not None:
            cfgm.set("motor", "stop_latency_s", round(latency, 4))
            print("    Software latency key -> neutral written + read back: %.1f ms" % (latency * 1000))
        print("\n[5/5] Short reverse jog.")
        _jog(motor, REVERSE, m["jog_duration_s"])
        cfgm.mark("stop_reliable", ask_yes_no("  Did the motor PHYSICALLY stop promptly every time?"))
        print("  Saved. Position estimate is INVALID until home is verified.")
    finally:
        motor.disarm()


def calib_slowest_duty(cfgm, motor, direction):
    m = cfgm.motor
    key = "forward_duty" if direction == FORWARD else "reverse_duty"
    other = REVERSE if direction == FORWARD else FORWARD
    original = m[key]
    if not _powered_preamble(cfgm, motor, "powered_calibration", "disengaged"):
        return
    print("\nFind the SLOWEST RELIABLE %s duty. Neutral = %d. %s is %s neutral." % (
        direction.upper(), m["neutral_duty"], direction, "below" if m[key] < m["neutral_duty"] else "above"))
    print("Commands (then Enter): j = jog %s, b = jog %s, + = faster (away from neutral), "
          "- = slower (toward neutral), a = accept, q = quit without saving" % (direction, other))
    print("The program never changes the duty by itself, even if the motor stalls.")
    try:
        while True:
            print("  %s = %d (register %d, %+d from neutral), step %d, channel %d" % (
                key, m[key], register_readback(m[key]), m[key] - m["neutral_duty"], m["duty_step"], motor.channel))
            cmd = input("  > ").strip().lower()
            if cmd == "j":
                _jog(motor, direction, m["jog_duration_s"])
            elif cmd == "b":
                _jog(motor, other, m["jog_duration_s"])
            elif cmd in ("+", "-"):
                new, msg = nudge_duty(m, direction, faster=(cmd == "+"))
                m[key] = new
                print("  " + msg)
            elif cmd == "a":
                if ask_yes_no("  Accept %d? It should move reliably in 3+ jogs in a row." % m[key]):
                    for k in ("%s_deg_per_s" % direction, "%s_overrun_deg" % direction):
                        m[k] = None
                    m["%s_speed_trials" % direction] = []
                    cfgm.save()
                    cfgm.unmark(["%s_speed" % direction, "%s_direction" % direction, "eject_angle"],
                                "duty changed; repeat 4 -> 1, 4 -> 4, 4 -> 5")
                    print("  Saved. Repeat the powered response test (4 -> 1), speeds (4 -> 4), ejection (4 -> 5).")
                    return
            elif cmd == "q":
                m[key] = original
                return
    finally:
        motor.disarm()


def _timed_run_until_key(motor, direction, cap):
    input("  Press Enter to start, then SPACE the moment the target is reached...")
    describe_move(motor, direction, cap)
    with KeyWatcher() as keys:
        keys.drain()
        code, msg, elapsed = run_bounded(motor, direction, keys, max_run_s=cap, track_estimate=False,
                                         stop_keys=" s")
    report_after_move(motor, code, msg, elapsed)
    return code, elapsed


def calib_measure_speeds(cfgm, motor):
    m = cfgm.motor
    if not _powered_preamble(cfgm, motor, "manual_motor", "engaged"):
        return
    try:
        if not ask_yes_no("Is the piston at its fully retracted HOME position now?"):
            print("Move it home with short jogs first (menu 5), then return.")
            return
        cap = m["max_move_duration_s"]
        print("\nFORWARD: press SPACE the instant the piston reaches FULL extension (about %.0f deg)." % m["max_extension_deg"])
        code, t_f = _timed_run_until_key(motor, FORWARD, cap)
        if code != "key":
            print("  Time cap reached before SPACE. Not recorded. Return home manually.")
            return
        ang_f = ask_float("  Degrees turned from home to when you pressed SPACE", m["max_extension_deg"], 1, 180)
        over_f = ask_float("  Extra degrees the axle coasted AFTER you pressed (0 if none)", 0, 0, 45)
        print("\nREVERSE: press SPACE the instant the piston is back HOME.")
        code, t_r = _timed_run_until_key(motor, REVERSE, cap)
        if code != "key":
            print("  Time cap reached before SPACE. Not recorded.")
            return
        ang_r = ask_float("  Degrees turned back to home", round(ang_f + over_f, 1), 1, 180)
        over_r = ask_float("  Extra degrees coasted AFTER you pressed (0 if none)", 0, 0, 45)
        for direction, ang, t, over in ((FORWARD, ang_f, t_f, over_f), (REVERSE, ang_r, t_r, over_r)):
            trials = m["%s_speed_trials" % direction]
            trials.append(round(ang / t, 4))
            del trials[:-5]
            m["%s_deg_per_s" % direction] = round(statistics.mean(trials), 4)
            m["%s_overrun_deg" % direction] = max(m["%s_overrun_deg" % direction] or 0.0, over)
            cfgm.mark("%s_speed" % direction, len(trials) >= 2, "%d trial(s) at duty %d" % (
                len(trials), m["%s_duty" % direction]))
        cfgm.save()
        print("\n  forward %.2f deg/s %s, coast %.1f deg | reverse %.2f deg/s %s, coast %.1f deg" % (
            m["forward_deg_per_s"], m["forward_speed_trials"], m["forward_overrun_deg"],
            m["reverse_deg_per_s"], m["reverse_speed_trials"], m["reverse_overrun_deg"]))
        if len(m["forward_speed_trials"]) < 2:
            print("  Run this measurement at least once more (3 trials recommended).")
        verify_home_interactive(motor)
    finally:
        motor.disarm()


def calib_eject_angle(cfgm, motor):
    m = cfgm.motor
    if not _powered_preamble(cfgm, motor, "timed_motion", "engaged"):
        return
    try:
        if not verify_home_interactive(motor):
            return
        print("\nEJECTION ANGLE. Step forward until the PISTON FACE is flush with (or just past) the")
        print("platform edge. Commands (then Enter): f = step forward, r = step back, m = mark, q = abort")
        step = min(m["jog_duration_s"], 0.5)
        while True:
            print("  " + motor.est.text())
            cmd = input("  > ").strip().lower()
            if cmd in ("f", "r"):
                direction = FORWARD if cmd == "f" else REVERSE
                describe_move(motor, direction, step)
                with KeyWatcher() as keys:
                    code, msg, el = run_bounded(motor, direction, keys, max_run_s=step)
                report_after_move(motor, code, msg, el)
                if code == "uncertain":
                    return
            elif cmd == "m":
                angle = round(motor.est.nominal + m["eject_margin_deg"], 2)
                needed_hi = angle * (1 + motor.uncertainty(FORWARD)) + 4 * motor.overrun(FORWARD)
                if needed_hi > motor.forward_limit:
                    print("  REFUSED: reaching %.1f deg could let the upper bound reach %.1f deg (> %.1f limit). "
                          "Repeat speed trials for a tighter estimate." % (angle, needed_hi, motor.forward_limit))
                    cfgm.mark("eject_angle", False, "infeasible within travel limit")
                    break
                ok = ask_yes_no("  Is the piston face at/past the platform edge (all blocks would be off)?")
                cfgm.set("motor", "eject_angle_deg", angle)
                cfgm.mark("eject_angle", ok, "nominal %.1f + margin" % motor.est.nominal)
                print("  Saved eject_angle_deg = %.1f" % angle)
                break
            elif cmd == "q":
                break
        print("  Retracting toward the estimated home...")
        with KeyWatcher() as keys:
            timed_retract(motor, keys)
        print("  " + motor.neutral_report())
        verify_home_interactive(motor)
    finally:
        motor.disarm()


SETTINGS = [
    # key, type, what changing it invalidates
    ("neutral_duty", int, "all"), ("forward_duty", int, "forward"), ("reverse_duty", int, "reverse"),
    ("duty_step", int, None), ("channel", int, "all"), ("target_frequency_hz", float, "all"),
    ("jog_duration_s", float, None), ("max_extension_deg", float, "eject"),
    ("max_move_duration_s", float, None), ("direction_change_delay_s", float, None),
    ("speed_uncertainty_fraction", float, None), ("extension_safety_margin_deg", float, "eject"),
    ("max_position_uncertainty_deg", float, None), ("eject_margin_deg", float, "eject"),
    ("max_duty_offset", int, None),
]
_POWERED_ITEMS = ["pwm_channel", "neutral_stops_motor", "forward_direction", "reverse_direction",
                  "stop_reliable", "forward_speed", "reverse_speed", "eject_angle"]


def apply_setting(cfgm, motor, key, value):
    """Change one motor setting and invalidate exactly what depends on it. Returns a message."""
    kind = dict((k, (t, inv)) for k, t, inv in SETTINGS)[key]
    value = kind[0](value)
    m = cfgm.motor
    old = m[key]
    if key in ("channel", "target_frequency_hz"):
        motor.reconfigure_output(channel=value if key == "channel" else None,
                                 frequency=value if key == "target_frequency_hz" else None)
    else:
        m[key] = value
    if key in ("neutral_duty", "forward_duty", "reverse_duty", "max_duty_offset"):
        problems = cfgm.duty_problems()
        if problems:
            m[key] = old
            return "refused: " + "; ".join(problems)
    if key == "neutral_duty":
        motor.write_neutral()
    inv = kind[1]
    if inv == "all":
        cfgm.unmark(_POWERED_ITEMS, "%s changed" % key, save=False)
        for k in ("forward_deg_per_s", "reverse_deg_per_s", "forward_overrun_deg", "reverse_overrun_deg"):
            m[k] = None
        m["forward_speed_trials"], m["reverse_speed_trials"] = [], []
    elif inv in ("forward", "reverse"):
        cfgm.unmark(["%s_direction" % inv, "%s_speed" % inv, "eject_angle"], "%s changed" % key, save=False)
        m["%s_deg_per_s" % inv] = None
        m["%s_overrun_deg" % inv] = None
        m["%s_speed_trials" % inv] = []
    elif inv == "eject":
        cfgm.unmark(["eject_angle"], "%s changed" % key, save=False)
    cfgm.save()
    return "%s: %r -> %r" % (key, old, m[key])


def calib_settings(cfgm, motor):
    m = cfgm.motor
    while True:
        print("\nMotor settings (duty values are raw Adafruit duty_cycle numbers):")
        for i, (k, _, _) in enumerate(SETTINGS, 1):
            extra = "  (register %d)" % register_readback(m[k]) if k.endswith("_duty") else ""
            print("  %2d. %-30s %s%s" % (i, k, m[k], extra))
        choice = input("Number to change (Enter = back): ").strip()
        if not choice:
            return
        if not choice.isdigit() or not 1 <= int(choice) <= len(SETTINGS):
            continue
        key = SETTINGS[int(choice) - 1][0]
        value = ask_float("  New value for %s" % key, m[key])
        print("  " + apply_setting(cfgm, motor, key, value))
        if motor.connected:
            print("  " + motor.neutral_report())


def run_motor_calibration(cfgm, motor):
    while True:
        m = cfgm.motor
        print("\n=== MOTOR CALIBRATION ===  channel %d | forward %d | neutral %d | reverse %d | step %d" % (
            motor.channel, m["forward_duty"], m["neutral_duty"], m["reverse_duty"], m["duty_step"]))
        missing = cfgm.missing("powered_calibration")
        if missing:
            print("Powered options are LOCKED until:\n  - " + "\n  - ".join(missing))
        print("  1. Powered response test (linkage DISENGAGED): neutral / CW / CCW / stop")
        print("  2. Find slowest reliable FORWARD duty")
        print("  3. Find slowest reliable REVERSE duty")
        print("  4. Measure speeds and coast (linkage ENGAGED): home -> full extension -> home")
        print("  5. Measure ejection angle")
        print("  6. Settings (duty values, step, channel, frequency, jog, limits)")
        print("  7. Back")
        choice = input("Choice: ").strip()
        try:
            if choice == "1":
                calib_powered_response(cfgm, motor)
            elif choice == "2":
                calib_slowest_duty(cfgm, motor, FORWARD)
            elif choice == "3":
                calib_slowest_duty(cfgm, motor, REVERSE)
            elif choice == "4":
                calib_measure_speeds(cfgm, motor)
            elif choice == "5":
                calib_eject_angle(cfgm, motor)
            elif choice == "6":
                calib_settings(cfgm, motor)
            elif choice == "7":
                return
        except MotorFault as exc:
            motor.stop("fault")
            print("MOTOR FAULT: %s\n%s" % (exc, motor.neutral_report()))


# ==========================================================================
# Menu 5: manual control
# ==========================================================================
def run_manual_control(cfgm, motor, home_switch=None):
    m = cfgm.motor
    try:
        motor.arm("manual_motor")
    except MotorFault as exc:
        print(str(exc))
        return
    if not ask_yes_no("Is the TurtleBot 4 stationary and the navigation program NOT driving it?"):
        motor.disarm()
        return
    tracked = bool(motor.estimate_valid and motor.speed(FORWARD) and motor.speed(REVERSE))
    print("\n=== MANUAL MOTOR CONTROL === channel %d (single keys, no Enter)" % motor.channel)
    print("  f = forward (duty %d) %.2f s   r = reverse (duty %d) %.2f s   s/SPACE = stop" % (
        m["forward_duty"], m["jog_duration_s"], m["reverse_duty"], m["jog_duration_s"]))
    print("  h = estimated return home   q = stop and exit   Ctrl+C = stop and exit")
    print("  " + ("Travel limits ACTIVE. " + motor.est.text() if tracked else
                  "Position estimate NOT valid: time limits only. Watch the mechanism."))
    try:
        with KeyWatcher() as keys:
            while True:
                key = keys.poll()
                if key in ("s", " "):
                    motor.stop("key")
                    print("\r  " + motor.neutral_report())
                elif key == "q":
                    break
                elif key in ("f", "r") and motor.direction is None:
                    direction = FORWARD if key == "f" else REVERSE
                    try:
                        print("\r  %s duty %d on channel %d for up to %.2f s" % (
                            direction, motor.duty_for(direction), motor.channel, m["jog_duration_s"]))
                        motor.start(direction, max_run_s=m["jog_duration_s"], track_estimate=tracked)
                    except MotorFault as exc:
                        print("\r  refused: %s" % exc)
                elif key == "h" and motor.direction is None:
                    try:
                        code, msg = timed_retract(motor, keys, home_switch)
                        print("\r  %s. %s" % (msg, motor.neutral_report()))
                        with keys.suspended():
                            verify_home_interactive(motor, home_switch)
                        tracked = bool(motor.estimate_valid and motor.speed(FORWARD) and motor.speed(REVERSE))
                    except MotorFault as exc:
                        print("\r  refused: %s" % exc)
                result = motor.poll()
                if result:
                    print("\r  %s. %s" % (result[1], motor.neutral_report()))
                    if result[0] == "uncertain":
                        motor.latch_fault(result[1])
                        break
                motor.sleep(0.005)
    finally:
        motor.disarm()
        print("Manual control ended. " + motor.neutral_report())
