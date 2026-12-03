#!/usr/bin/env python3
"""
delivery_controller.py - Main program: startup menu and the delivery state machine.

Run:   python3 delivery_controller.py        (from the project folder, motor_env active)

Prototype delivery-counting rule (your team's mechanical assumption, NOT a sensor):
    when the NEXT distinct block becomes fully visible to the Pixy2, the previous
    block is assumed to have been pushed off the platform.
The LAST block has no next block, so it is pushed to the calibrated ejection
angle (piston face at the platform edge) and the camera is checked afterwards.
"""

import signal
import time

import delivery_protocol as P
from config_manager import ConfigManager, StateStore
from motor_controller import (FORWARD, HomeSwitch, KeyWatcher, MotorController,
                              MotorFault, NullKeys, ask_yes_no,
                              run_bounded, run_hardware_diagnostics, run_manual_control,
                              run_motor_calibration, timed_retract, verify_home_interactive)
from navigation_interface import NavigationError, Ros2Navigation, StandaloneNavigation
from pixy_controller import (BlockAnalyzer, BlockSequenceDetector, CameraError, PixyCamera,
                             api_report, run_camera_setup, run_camera_test)


class SequenceFault(Exception):
    pass


class OperatorStop(Exception):
    pass


class _NullKeysCM(object):
    def __enter__(self):
        return NullKeys()

    def __exit__(self, *exc):
        return False


# ==========================================================================
# Delivery state machine
# ==========================================================================
class DeliverySequencer:
    """
    States (logged as they happen):
      PREFLIGHT -> FIND_FIRST -> [TRAVEL] -> UNLOAD_TO_NEXT ... -> FINAL_EJECT
      -> UNLOADING_COMPLETE -> [RETRACT] -> ALL_COMPLETE -> RETURN_START
      any problem -> FAULT (motor stopped, fault latched until acknowledged)
    """

    STOP_KEYS = (" ", "s", "q")

    def __init__(self, cfgm, motor, camera, nav, ask=None, log=print, keys_cm=None,
                 home_switch=None, post_check_s=0.5):
        self.cfgm = cfgm
        self.motor = motor
        self.camera = camera
        self.nav = nav
        self.ask = ask or ask_yes_no
        self.log = log
        self.keys_cm = keys_cm or (lambda: KeyWatcher())
        self.home_switch = home_switch
        self.post_check_s = post_check_s
        self.analyzer = None
        self.state = "IDLE"
        self.delivered = 0
        self.total = 0

    def _set_state(self, name):
        self.state = name

    # ---- preflight --------------------------------------------------------
    def preflight(self, level, n_blocks=None):
        problems = self.cfgm.missing(level)
        if self.motor.fault:
            problems.insert(0, "fault latched: %s" % self.motor.fault)
        if not self.motor.connected:
            problems.insert(0, "PCA9685 not connected")
        if n_blocks is not None and n_blocks not in (1, 2, 3):
            problems.append("number of loaded blocks must be 1, 2 or 3 (got %r)" % (n_blocks,))
        return problems

    def confirm_home(self):
        self.log(self.motor.est.text() + ("" if self.motor.estimate_valid else " (NOT trusted)"))
        if self.home_switch is not None and self.home_switch.enabled and self.home_switch.at_home():
            self.motor.confirm_home("home switch")
            return True
        if self.ask("Is the piston FULLY RETRACTED at home right now (look at it)?"):
            self.motor.confirm_home()
            return True
        return False

    # ---- motion core --------------------------------------------------------
    def _push(self, detector, nav_check, target_nominal=None):
        """
        Extend the piston until: the detector reports a new block (motor stopped FIRST),
        the nominal target angle is reached, or a safety stop. Returns ('new', blob)
        or ('target', None). Raises SequenceFault / OperatorStop with the motor stopped.
        """
        cam_timeout = self.cfgm.camera["frame_timeout_s"]
        latest = self.camera.latest()
        seq = latest.seq if latest is not None else 0
        with self.keys_cm() as keys:
            try:
                self.motor.start(FORWARD)
                while True:
                    try:
                        frame = self.camera.wait_for_frame(seq, cam_timeout)
                    except CameraError as exc:
                        self.motor.stop("camera error")
                        raise SequenceFault("camera communication failed: %s" % exc)
                    if frame is None:
                        self.motor.stop("camera timeout")
                        raise SequenceFault("no camera frame for %.2f s" % cam_timeout)
                    seq = frame.seq
                    kind, value = detector.update(self.analyzer.analyze(frame))
                    if kind == "new":
                        self.motor.stop("block detected")        # <- before anything else
                        return "new", value
                    if kind == "fault":
                        self.motor.stop("invalid detection")
                        raise SequenceFault("uncertain block identification: %s" % value)
                    result = self.motor.poll()
                    if result:
                        raise SequenceFault("motor stopped: %s" % result[1])
                    if target_nominal is not None and self.motor.est.nominal >= target_nominal:
                        self.motor.stop("target reached")
                        return "target", None
                    if keys.poll() in self.STOP_KEYS:
                        self.motor.stop("operator")
                        raise OperatorStop("stopped by operator key")
                    ok, reason = nav_check()
                    if not ok:
                        self.motor.stop("navigation")
                        raise SequenceFault("navigation condition lost: %s" % reason)
            except BaseException:
                self.motor.stop("exception")
                raise

    def find_first_block(self):
        """Check the camera BEFORE moving; push only if no full block is visible yet."""
        self._set_state("FIND_FIRST")
        det = BlockSequenceDetector(self.analyzer, "first")
        seq = 0
        for _ in range(self.cfgm.camera["confirm_frames"] + 1):
            try:
                frame = self.camera.wait_for_frame(seq, self.cfgm.camera["frame_timeout_s"] * 4)
            except CameraError as exc:
                raise SequenceFault("camera communication failed: %s" % exc)
            if frame is None:
                raise SequenceFault("camera is not delivering frames")
            seq = frame.seq
            kind, value = det.update(self.analyzer.analyze(frame))
            if kind == "new":
                self.log("A full %s block is already visible - no piston movement needed." % value.color)
                return value
            if kind == "fault":
                raise SequenceFault("uncertain block identification: %s" % value)
        self.nav.announce(P.UNL_DETECTING, delivered=0, total=self.total)
        kind, blob = self._push(det, self.nav.stationary_ok)
        self.log("First block: %s (piston stopped). %s" % (blob.color.upper(), self.motor.est.text()))
        return blob

    def travel(self, color):
        self._set_state("TRAVEL")
        self.log("Requesting navigation to the %s station (motor stopped)." % color.upper())
        req = self.nav.request_destination(color)
        self.nav.wait_for_arrival(req, color)
        self.log("Robot at the %s station and stationary (request %s)." % (color.upper(), req))
        return req

    def unload_to_next(self, current, req, station):
        self._set_state("UNLOAD_TO_NEXT")
        self.nav.announce(P.UNL_UNLOADING, active_req=req, color=station, delivered=self.delivered,
                          total=self.total)
        det = BlockSequenceDetector(self.analyzer, "next", reference=current)
        kind, blob = self._push(det, lambda: self.nav.holding_ok(req, station))
        return blob

    def final_eject(self, current, req, station):
        self._set_state("FINAL_EJECT")
        m = self.motor
        target = self.cfgm.motor["eject_angle_deg"]
        u = m.uncertainty(FORWARD)
        needed_hi = m.est.hi + max(0.0, target - m.est.nominal) * (1 + u) + m.overrun(FORWARD)
        if needed_hi > m.forward_limit:
            raise SequenceFault("final ejection to %.1f deg would exceed the safe travel limit "
                                "(upper bound %.1f > %.1f deg). Manual unloading required." % (
                                    target, needed_hi, m.forward_limit))
        if m.est.nominal < target:
            self.nav.announce(P.UNL_UNLOADING, active_req=req, color=station,
                              delivered=self.delivered, total=self.total)
            det = BlockSequenceDetector(self.analyzer, "next", reference=current)
            kind, blob = self._push(det, lambda: self.nav.holding_ok(req, station),
                                    target_nominal=target)
            if kind == "new":
                raise SequenceFault("another %s block appeared during the final ejection - more blocks "
                                    "loaded than the %d declared?" % (blob.color, self.total))
        # Post-check: the camera must no longer see a block where the last one was.
        seen, n, seq = 0, 0, 0
        end = self.motor.clock() + self.post_check_s
        while self.motor.clock() < end or n < 3:
            try:
                frame = self.camera.wait_for_frame(seq, self.cfgm.camera["frame_timeout_s"])
            except CameraError as exc:
                raise SequenceFault("camera failed during final check: %s; confirm manually" % exc)
            if frame is None:
                raise SequenceFault("camera silent during final check; confirm the last block manually")
            seq = frame.seq
            n += 1
            an = self.analyzer.analyze(frame)
            if an.leading is not None and an.leading.color is not None \
                    and an.leading.perp >= 0.5 * current.perp:
                seen += 1
            if n >= 60:
                break
        if seen * 2 >= n:
            raise SequenceFault("final %s block is still visible after the ejection movement - "
                                "manual confirmation required" % current.color)
        self.log("Final block no longer visible after the calibrated ejection movement "
                 "(presumed delivered).")

    def retract(self, req, station):
        self._set_state("RETRACT")
        ok, reason = self.nav.holding_ok(req, station) if req is not None else (True, "")
        if not ok:
            raise SequenceFault("robot not confirmed stationary for retraction: %s" % reason)
        self.nav.announce(P.UNL_RETRACTING, active_req=req)
        def check():
            if req is None:
                return None
            ok_now, why = self.nav.holding_ok(req, station)
            return None if ok_now else why

        with self.keys_cm() as keys:
            code, msg = timed_retract(self.motor, keys, self.home_switch, abort_check=check)
        if code in ("abort", "uncertain"):
            raise SequenceFault("retraction stopped: %s" % msg)
        self.nav.announce(P.UNL_UNLOADING_COMPLETE, active_req=req)
        if self.home_switch is not None and self.home_switch.enabled and self.home_switch.at_home():
            self.motor.confirm_home("home switch")
            self.log("Home switch confirms home.")
        elif self.ask("Estimated return complete. Is the piston FULLY RETRACTED at home?"):
            self.motor.confirm_home()
        else:
            self.log("Home NOT verified - position marked uncertain. Use menu 8 before the next run.")
            self.motor.state.update(estimate_valid=False, home_verified=False)

    # ---- full sequence -------------------------------------------------------
    def run(self, n_blocks, retract=None):
        """
        retract: None = automatic if enabled in config else ask the operator;
                 True/False = force. Returns a result dict.
        """
        result = {"status": "fault", "delivered": 0, "colors": [], "trips": [], "message": ""}
        problems = self.preflight("delivery", n_blocks)
        if problems:
            result["message"] = "refused: " + "; ".join(problems)
            self.log("Cannot start:\n  - " + "\n  - ".join(problems))
            return result
        if not self.confirm_home():
            result["message"] = "refused: piston home not confirmed"
            return result
        self.total, self.delivered = n_blocks, 0
        self.analyzer = BlockAnalyzer(self.cfgm.camera)
        req, station = None, None
        try:
            self.motor.arm("delivery")
            current = self.find_first_block()
            result["colors"].append(current.color)
            while True:
                if station != current.color:
                    req = self.travel(current.color)
                    station = current.color
                    result["trips"].append(station)
                remaining = self.total - self.delivered
                if remaining == 1:
                    self.final_eject(current, req, station)
                    self.delivered += 1
                    break
                nxt = self.unload_to_next(current, req, station)
                self.delivered += 1   # mechanical assumption: previous block is now off
                self.log("Block %d delivered at %s (next block %s fully visible). %s" % (
                    self.delivered, station.upper(), nxt.color.upper(), self.motor.est.text()))
                result["colors"].append(nxt.color)
                current = nxt
            result["delivered"] = self.delivered
            self.log("All %d block(s) delivered (last one presumed)." % self.delivered)
            self.nav.announce(P.UNL_UNLOADING_COMPLETE, active_req=req, delivered=self.delivered,
                              total=self.total)
            do_retract = retract
            if do_retract is None:
                do_retract = bool(self.cfgm.motor["auto_retract_enabled"]) or self.ask(
                    "Retract the piston now (estimated return; you then verify home)?")
            if do_retract:
                self.retract(req, station)
            self._set_state("ALL_COMPLETE")
            self.motor.stop("complete")
            rs = self.nav.request_return_start()
            self.nav.announce(P.UNL_ALL_COMPLETE, next_req=rs, delivered=self.delivered,
                              total=self.total)
            result["status"] = "complete"
            result["message"] = "delivered %d" % self.delivered
            return result
        except OperatorStop as exc:
            self.motor.stop("operator")
            result.update(status="stopped", delivered=self.delivered, message=str(exc))
            self.motor.latch_fault("Operator stop during delivery after %d block(s); verify the "
                                   "platform and piston before continuing." % self.delivered)
            self.nav.announce(P.UNL_FAULT, detail=str(exc))
            return result
        except (SequenceFault, NavigationError, MotorFault) as exc:
            self.motor.stop("fault")
            self._set_state("FAULT")
            result.update(status="fault", delivered=self.delivered, message=str(exc))
            self.motor.latch_fault("%s (after %d delivered)" % (exc, self.delivered))
            self.nav.announce(P.UNL_FAULT, detail=str(exc))
            self.log("FAULT: %s\nMotor stopped. Inspect the robot, then acknowledge the fault in the menu."
                     % exc)
            return result
        except BaseException:
            self.motor.stop("exception")
            try:
                self.nav.announce(P.UNL_FAULT, detail="controller exception")
            except Exception:
                pass
            raise
        finally:
            self.motor.stop("end")
            self.motor.armed_level = None

    def single_block_test(self):
        """Menu 6: push until the first block is fully visible, stop, report. No navigation."""
        problems = self.preflight("single_block")
        if problems:
            self.log("Cannot start:\n  - " + "\n  - ".join(problems))
            return None
        if not self.confirm_home():
            return None
        self.analyzer = BlockAnalyzer(self.cfgm.camera)
        self.total = 1
        try:
            self.motor.arm("single_block")
            blob = self.find_first_block()
            d = blob.det
            self.log("DETECTED %s (signature %d): x=%d y=%d w=%d h=%d area=%d index=%d age=%d" % (
                blob.color.upper(), d.sig, d.x, d.y, d.w, d.h, d.w * d.h, d.index, d.age))
            return blob
        except (SequenceFault, MotorFault, OperatorStop) as exc:
            self.motor.stop("fault")
            self.log("Stopped: %s" % exc)
            if not isinstance(exc, OperatorStop):
                self.motor.latch_fault(str(exc))
            return None
        finally:
            self.motor.stop("end")
            self.motor.armed_level = None


# ==========================================================================
# Menu
# ==========================================================================
def ask_block_count():
    while True:
        text = input("How many blocks are loaded? (1, 2 or 3; 0 = cancel): ").strip()
        if text in ("0", "1", "2", "3"):
            return int(text)


class App:
    def __init__(self):
        self.cfgm = ConfigManager()
        self.state = StateStore()
        self.motor = MotorController(self.cfgm, self.state)
        self.camera = None
        self.home_switch = HomeSwitch(self.cfgm.motor["home_switch"])

    def connect_motor(self):
        """Startup: set frequency and write NEUTRAL only. Nothing else is written."""
        try:
            hz = self.motor.connect()
            print("PCA9685 ready: frequency readback %.4f Hz (software value)." % hz)
            print(self.motor.neutral_report())
        except Exception as exc:
            self.motor.driver = None
            self.motor.actual_hz = None
            print("PCA9685 NOT available (%s). Camera modes still work." % exc)

    def get_camera(self):
        if self.camera is None:
            cam = PixyCamera(self.cfgm.camera)
            info = cam.open()
            print("Pixy2 connected: frame %dx%d, program %s." % (
                info["width"], info["height"], self.cfgm.camera["program"]))
            self.camera = cam
        return self.camera

    def close_camera(self):
        if self.camera is not None:
            self.camera.close()
            self.camera = None

    def status_line(self, level):
        problems = self.cfgm.missing(level)
        return "ready" if not problems else "LOCKED - press L to see why"

    def show_locks(self):
        for label, level in (("4 Motor calibration (powered)", "powered_calibration"),
                             ("5 Manual motor control", "manual_motor"),
                             ("6 Single-block test", "single_block"),
                             ("7 / 9 Delivery", "delivery")):
            problems = self.cfgm.missing(level)
            print("\n%s: %s" % (label, "READY" if not problems else "LOCKED because:"))
            for p in problems:
                print("   - " + p)
        if self.cfgm.waived_items():
            print("\nWaived (not measured): " + ", ".join(self.cfgm.waived_items()))

    def menu(self):
        while True:
            fault = self.motor.fault
            print("\n================ TURTLEBOT 4 BLOCK DELIVERY ================")
            if fault:
                print("!! FAULT LATCHED: %s" % fault)
                print("   A. Acknowledge fault (after inspecting the robot)")
            print(" Piston: %s | home verified: %s" % (self.motor.est.text(), self.motor.home_verified))
            print("  1. Hardware diagnostics (motor battery DISCONNECTED)")
            print("  2. Pixy2 camera test")
            print("  3. Camera setup / verification")
            print("  4. Motor calibration                     [%s]" % self.status_line("powered_calibration"))
            print("  5. Manual motor control                  [%s]" % self.status_line("manual_motor"))
            print("  6. Single-block detection and stop test  [%s]" % self.status_line("single_block"))
            print("  7. Standalone delivery sequence          [%s]" % self.status_line("delivery"))
            print("  8. Piston retraction and home verification")
            print("  9. ROS 2 navigation integration          [%s]" % self.status_line("delivery"))
            print(" 10. View / reset configuration")
            print(" 11. Exit")
            print(" 12. QUICK DEMO (continuous motion, saved settings, no calibration menus)")
            print(" 13. QUICK DEMO - DRY RUN (motor never energised)")
            print(" 14. Quick Demo settings (duties, travel budget, final ejection run)")
            print(" 15. Direct motor test console (f 5600 0.25 / r 6100 0.25 / s / q)")
            print("  L. Show exactly why options are locked")
            choice = input("Choice: ").strip().lower()
            try:
                if choice == "a" and fault:
                    if input("Type ACK to confirm the robot was inspected and is safe: ").strip() == "ACK":
                        self.motor.acknowledge_fault()
                elif choice == "l":
                    self.show_locks()
                elif choice == "1":
                    run_hardware_diagnostics(self.cfgm, self.motor)
                elif choice == "2":
                    self.camera_test()
                elif choice == "3":
                    run_camera_setup(self.cfgm, self.get_camera())
                elif choice in ("4", "5", "6", "7", "8", "9") and fault:
                    print("Acknowledge the fault first (A).")
                elif choice == "4":
                    run_motor_calibration(self.cfgm, self.motor)
                elif choice == "5":
                    run_manual_control(self.cfgm, self.motor, self.home_switch)
                elif choice == "6":
                    self.single_block()
                elif choice == "7":
                    self.delivery(StandaloneNavigation())
                elif choice == "8":
                    self.retraction_menu()
                elif choice == "9":
                    self.ros_menu()
                elif choice == "10":
                    self.config_menu()
                elif choice in ("12", "13"):
                    self.quick_demo(dry_run=(choice == "13"))
                elif choice == "14":
                    import quick_demo
                    quick_demo.run_setup_entry(driver=self.motor.driver)
                elif choice == "15":
                    import motor_test
                    import quick_demo
                    dcfg, st = quick_demo.DemoConfig(), quick_demo.DemoState()
                    dm = quick_demo.DemoMotor(dcfg, st, driver=self.motor.driver)
                    try:
                        dm.connect()
                        motor_test.console(dcfg, dm)
                    except quick_demo.DemoFault as exc:
                        print("Motor test unavailable: %s" % exc)
                    finally:
                        if dm.connected:
                            dm.neutral()
                elif choice == "11":
                    return
            except CameraError as exc:
                self.motor.stop("camera")
                print("CAMERA ERROR: %s" % exc)
                self.close_camera()
            except MotorFault as exc:
                self.motor.stop("fault")
                print("MOTOR: %s\n%s" % (exc, self.motor.neutral_report()))

    # ---- individual menu entries ------------------------------------------------
    def quick_demo(self, dry_run):
        import quick_demo
        camera = None
        try:
            camera = self.get_camera()
        except Exception as exc:
            print("Pixy2 not available here (%s); Quick Demo will ask what to do." % exc)
        quick_demo.run_quick_demo(dry_run=dry_run, driver=None if dry_run else self.motor.driver,
                                  camera=camera, main_cfg=self.cfgm)

    def camera_test(self):
        try:
            for line in api_report(self.cfgm.camera.get("pixy_search_paths", [])):
                print(line)
        except CameraError as exc:
            print("PIXY MODULE: %s" % exc)
            return
        cam = self.get_camera()
        an = BlockAnalyzer(self.cfgm.camera) if self.cfgm.camera["red_signature"] is not None else None
        run_camera_test(cam, an)

    def single_block(self):
        seq = DeliverySequencer(self.cfgm, self.motor, self.get_camera(), StandaloneNavigation(),
                                home_switch=self.home_switch)
        if not ask_yes_no("Load ONE block. Robot stationary and you are at the motor cutoff?"):
            return
        seq.single_block_test()

    def delivery(self, nav):
        problems = self.cfgm.missing("delivery")
        if problems:
            print("Delivery is locked:\n  - " + "\n  - ".join(problems))
            return
        cam = self.get_camera()
        n = ask_block_count()
        if n == 0:
            print("No blocks loaded - nothing to do (motor not moved).")
            return
        if isinstance(nav, StandaloneNavigation) and not ask_yes_no(
                "Robot at START and stationary, you are at the motor cutoff?"):
            return
        seq = DeliverySequencer(self.cfgm, self.motor, cam, nav, home_switch=self.home_switch)
        print("Press SPACE or s at any time to stop the piston (Ctrl+C also stops).")
        result = seq.run(n)
        print("\nRESULT: %s - %s. Colours seen: %s. Stations visited: %s" % (
            result["status"].upper(), result["message"], result["colors"], result["trips"]))
        if result["status"] == "complete" and not isinstance(nav, StandaloneNavigation):
            print("Return-to-START requested from the navigator.")

    def retraction_menu(self):
        m = self.cfgm.motor
        while True:
            print("\n=== RETRACTION / HOME ===  %s | auto-retract %s | validated %s | home switch %s" % (
                self.motor.est.text(), m["auto_retract_enabled"], m["retraction_validated"],
                "enabled" if self.home_switch.enabled else "none"))
            print("  1. Estimated retraction toward home (then verify)")
            print("  2. Verify / confirm home now")
            print("  3. Validate retraction (partial extension, then retraction)")
            print("  4. Enable / disable automatic retraction after delivery")
            print("  5. Configure optional home limit switch")
            print("  6. Back")
            c = input("Choice: ").strip()
            if c == "1":
                self.motor.arm("timed_motion")
                if not ask_yes_no("Robot stationary and navigation not driving?"):
                    self.motor.disarm()
                    continue
                try:
                    with KeyWatcher() as keys:
                        code, msg = timed_retract(self.motor, keys, self.home_switch)
                    print("  " + msg)
                    verify_home_interactive(self.motor, self.home_switch)
                finally:
                    self.motor.disarm()
            elif c == "2":
                verify_home_interactive(self.motor, self.home_switch)
            elif c == "3":
                self.validate_retraction()
            elif c == "4":
                if not m["auto_retract_enabled"] and not m["retraction_validated"]:
                    print("  Validate retraction first (option 3).")
                else:
                    self.cfgm.set("motor", "auto_retract_enabled", not m["auto_retract_enabled"])
            elif c == "5":
                pin = input("  GPIO (BCM) pin of the home switch, blank = disable: ").strip()
                if pin.isdigit():
                    self.cfgm.motor["home_switch"] = {"enabled": True, "gpio_pin": int(pin),
                                                      "active_low": ask_yes_no("  Switch connects the pin to GND when pressed?")}
                else:
                    self.cfgm.motor["home_switch"] = {"enabled": False, "gpio_pin": None, "active_low": True}
                self.cfgm.save()
                self.home_switch = HomeSwitch(self.cfgm.motor["home_switch"])
                if self.home_switch.error:
                    print("  " + self.home_switch.error)
            elif c == "6":
                return

    def validate_retraction(self):
        m = self.cfgm.motor
        self.motor.arm("timed_motion")
        try:
            if not ask_yes_no("Platform empty, robot stationary, you are at the cutoff?"):
                return
            if not verify_home_interactive(self.motor, self.home_switch):
                return
            for fraction in (0.5, 1.0):
                target = self.motor.forward_limit * fraction * 0.9
                print("\nExtending to about %.0f deg (%s extension)..." % (target, "partial" if fraction < 1 else "full"))
                with KeyWatcher() as keys:
                    run_bounded(self.motor, FORWARD, keys,
                                max_run_s=max(0.05, (target - self.motor.est.nominal) / m["forward_deg_per_s"]))
                    print("  " + self.motor.est.text())
                    code, msg = timed_retract(self.motor, keys, self.home_switch)
                print("  " + msg)
                if not ask_yes_no("  Did the piston end at home (within a few degrees)?"):
                    self.cfgm.set("motor", "retraction_validated", False)
                    print("  Not validated. Re-measure the reverse speed (menu 4) and try again.")
                    verify_home_interactive(self.motor, self.home_switch)
                    return
                self.motor.confirm_home()
            self.cfgm.set("motor", "retraction_validated", True)
            print("  Retraction validated for partial and full extension.")
        finally:
            self.motor.disarm()

    def ros_menu(self):
        n = self.cfgm.navigation
        while True:
            print("\n=== ROS 2 NAVIGATION ===")
            for k in ("request_topic", "nav_status_topic", "unload_status_topic", "heartbeat_timeout_s",
                      "ack_timeout_s", "travel_timeout_s"):
                print("   %-22s %s" % (k, n[k]))
            print("  1. Run delivery with trident_navigator (ROS 2)")
            print("  2. Listen to the navigator for 5 s (connection test, no motion)")
            print("  3. Change topic names / timeouts")
            print("  4. Back")
            c = input("Choice: ").strip()
            if c in ("1", "2"):
                if c == "1":
                    # Start the camera process BEFORE ROS threads exist (safer process fork).
                    self.get_camera()
                try:
                    nav = Ros2Navigation(n)
                except NavigationError as exc:
                    print(str(exc))
                    continue
                try:
                    if c == "2":
                        nav.monitor(5.0)
                    else:
                        time.sleep(1.0)
                        ok, reason = nav.stationary_ok()
                        if not ok:
                            print("Navigator not ready: %s" % reason)
                            continue
                        self.delivery(nav)
                finally:
                    nav.close()
            elif c == "3":
                for k in ("request_topic", "nav_status_topic", "unload_status_topic"):
                    v = input("  %s [%s]: " % (k, n[k])).strip()
                    if v:
                        n[k] = v if v.startswith("/") else "/" + v
                for k in ("heartbeat_timeout_s", "ack_timeout_s", "travel_timeout_s"):
                    v = input("  %s [%s]: " % (k, n[k])).strip()
                    if v:
                        try:
                            n[k] = float(v)
                        except ValueError:
                            print("  ignored (not a number)")
                self.cfgm.save()
            elif c == "4":
                return

    def config_menu(self):
        while True:
            print("\n".join(self.cfgm.summary_lines()))
            print("\nPiston state: %s" % self.state.data)
            print("\n  1. Reset camera calibration   2. Reset motor calibration   3. Reset safety checklist")
            print("  4. Reset EVERYTHING to defaults   5. Mark piston position uncertain   6. Back")
            c = input("Choice: ").strip()
            names = {"1": "camera", "2": "motor", "3": "verification", "4": "all"}
            if c in names:
                if input("Type RESET to confirm: ").strip() == "RESET":
                    self.cfgm.reset_section(names[c])
            elif c == "5":
                self.state.update(estimate_valid=False, home_verified=False)
            else:
                return


def parse_args(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="TurtleBot 4 block delivery controller")
    ap.add_argument("--demo", action="store_true", help="Quick Demo Mode (saved movement profile)")
    ap.add_argument("--dry-run", action="store_true",
                    help="with --demo: never energise the motor; unloading is simulated")
    ap.add_argument("--demo-setup", action="store_true",
                    help="edit Quick Demo settings (duties, travel budget, final ejection run)")
    ap.add_argument("--demo-set", nargs="+", metavar="KEY=VALUE",
                    help="set Quick Demo values directly: --demo-set forward_budget_s=SECONDS final_eject_s=SECONDS")
    ap.add_argument("--motor-test", action="store_true", help="direct motor test console")
    ap.add_argument("--standalone", action="store_true",
                    help="with --demo: terminal navigation (you confirm arrivals) instead of ROS 2")
    ap.add_argument("--sim-camera", action="store_true",
                    help="with --demo --dry-run: keyboard-simulated camera (no Pixy2 needed)")
    return ap.parse_args(argv)


def main(argv=None):
    def on_term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    args = parse_args(argv)
    if args.demo or args.dry_run:
        import quick_demo
        try:
            quick_demo.run_quick_demo(dry_run=args.dry_run, force_standalone=args.standalone,
                                      sim_camera=args.sim_camera)
        except KeyboardInterrupt:
            print("\nCtrl+C - neutral written, demo stopped.")
        return
    if args.demo_set:
        import quick_demo
        quick_demo.apply_set_args(args.demo_set)
        return
    if args.demo_setup:
        import quick_demo
        try:
            quick_demo.run_setup_entry()
        except KeyboardInterrupt:
            print("\nCtrl+C - neutral written.")
        return
    if args.motor_test:
        import motor_test
        motor_test.main([])
        return
    print("TurtleBot 4 block delivery controller")
    print("SAFETY: software cannot guarantee an emergency stop. Keep the physical motor cutoff in reach.")
    print("Until neutral is verified on the hardware (menu 4 -> 1), keep the motor battery DISCONNECTED.\n")
    app = App()
    if app.cfgm.migration_notes:
        print("config.json was migrated to the raw duty-cycle format (backup: config.json.v1-backup):")
        for note in app.cfgm.migration_notes:
            print("  - " + note)
        app.state.update(estimate_valid=False, home_verified=False)
        print("Piston position marked unverified: confirm home before timed movements.\n")
    if app.state.data.get("fault"):
        print("Previous fault: %s" % app.state.data["fault"])
    app.connect_motor()
    try:
        app.menu()
    except KeyboardInterrupt:
        print("\nCtrl+C - stopping motor.")
    finally:
        ok = app.motor.shutdown()
        app.close_camera()
        print(("Neutral written to the PCA9685 register (software check only). " if ok else
               "WARNING: neutral could NOT be confirmed in the register - use the physical cutoff. ") +
              "The PCA9685 keeps outputting its last value after this program exits.")


if __name__ == "__main__":
    main()
