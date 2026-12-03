#!/usr/bin/env python3
"""
simulation_test.py - Automated tests with a SIMULATED motor, camera, platform and navigator.

Run:   python3 simulation_test.py        (no hardware, no ROS needed)

What is simulated
  * VirtualClock: time advances only when the code sleeps or a camera frame is read,
    so a multi-minute delivery runs in milliseconds.
  * SimPWMDriver + World: the axle turns while a forward/reverse pulse is written
    (true speeds deliberately differ a little from the calibrated speeds, and the
    axle coasts after each stop). The piston face pushes a line of touching blocks;
    a block falls when its centre passes the platform edge.
  * SimCamera: renders what a side-facing Pixy2 would report (touching same-colour
    blocks merge into one blob, blobs are clipped at the image edges, fallen blocks
    vanish). Faults can be injected per frame.
  * SimNav: a scripted navigator (arrive, fail, wrong station, lose contact).

Passing these tests shows the LOGIC behaves as designed against this model.
It does NOT show that the real motor, MC29, PCA9685, Pixy2 or TurtleBot work.
"""

import itertools
import math
import os
import tempfile
import unittest

import delivery_protocol as P
from config_manager import VERIFICATION_ITEMS, ConfigManager, StateStore
from delivery_controller import DeliverySequencer
from motor_controller import (FORWARD, REVERSE, MotorController, MotorFault,
                              NullKeys, SimPWMDriver, apply_setting, nudge_duty, register_readback,
                              run_bounded, timed_retract)
from config_manager import migrate
from navigation_interface import NavigationError, StandaloneNavigation
from pixy_controller import (BlockAnalyzer, BlockSequenceDetector, CameraError, Detection,
                             Frame)

BLOCK_MM = 27.0
# The team's PixyMon-trained signatures: red 1, green 2, yellow 3.
RED_SIG, YELLOW_SIG, GREEN_SIG = 1, 3, 2
SIG = {"red": RED_SIG, "yellow": YELLOW_SIG, "green": GREEN_SIG}
COLORS = ("red", "yellow", "green")
CONFIRMED = {"channel": 12, "forward": 5600, "neutral": 5780, "reverse": 6100}


class VirtualClock:
    def __init__(self):
        self.t = 1000.0

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += max(0.0, dt)


class World:
    """Axle + slider + blocks. Linear crank model: face_mm = MM_PER_DEG * angle."""
    MM_PER_DEG = 120.0 / 90.0
    EDGE_MM = 90.0
    TRUE_FWD = 9.3       # deg/s (config says 9.0)
    TRUE_REV = 10.2      # deg/s (config says 10.0)
    COAST = 0.6          # deg after each stop (config says 1.0)

    def __init__(self, clock, colors, stuck=False, speed_fn=None):
        self.clock = clock
        self.speed_fn = speed_fn
        self.angle = 0.0
        self.max_angle = 0.0
        self.speed = 0.0
        self.last = clock.now()
        self.stuck = stuck
        n = len(colors)
        # index 0 = front block (delivered first); rear-most block touches the piston face
        self.blocks = [{"color": c, "rear": (n - 1 - i) * BLOCK_MM, "fallen": False}
                       for i, c in enumerate(colors)]
        self.motor = None

    def on_pwm(self, channel, duty):
        """Simulated MC29 on channel 12: it reacts to the 12-bit REGISTER value, like the chip."""
        if channel != CONFIRMED["channel"]:
            return
        self.update()
        reg, neutral = duty >> 4, CONFIRMED["neutral"] >> 4
        if reg == neutral:
            new = 0.0
        elif (reg < neutral) == (CONFIRMED["forward"] < CONFIRMED["neutral"]):
            new = self.TRUE_FWD            # same side of neutral as the confirmed forward value
        else:
            new = -self.TRUE_REV
        if new == 0.0 and self.speed != 0.0:
            self.angle += self.COAST if self.speed > 0 else -self.COAST
            self._move_blocks()
        self.speed = new

    def update(self):
        t = self.clock.now()
        factor = self.speed_fn(self.angle) if self.speed_fn else 1.0   # position-dependent crank speed
        self.angle += self.speed * factor * (t - self.last)
        self.last = t
        self.max_angle = max(self.max_angle, self.angle)
        self._move_blocks()

    def _move_blocks(self):
        face = self.MM_PER_DEG * max(self.angle, 0.0)
        push = face
        for b in reversed(self.blocks):
            if b["fallen"]:
                continue
            b["rear"] = max(b["rear"], push)
            push = b["rear"] + BLOCK_MM
        for b in self.blocks:
            if not b["fallen"] and not self.stuck and b["rear"] + BLOCK_MM / 2 > self.EDGE_MM:
                b["fallen"] = True

    @property
    def remaining(self):
        return [b["color"] for b in self.blocks if not b["fallen"]]


class SimCamera:
    W, H = 316, 208
    C0, C1 = 30.0, 100.0          # mm of platform visible across the image

    def __init__(self, world, clock, events, modifier=None, direction=1):
        self.world, self.clock, self.events = world, clock, events
        self.direction = direction       # -1: blocks move toward decreasing X (team's camera)
        self.modifier = modifier
        self.seq = 0
        self._latest = None
        self.scale = self.W / (self.C1 - self.C0)

    def render(self):
        self.world.update()
        vis = sorted([b for b in self.world.blocks if not b["fallen"]], key=lambda b: b["rear"])
        groups = []
        for b in vis:
            lo, hi = b["rear"], b["rear"] + BLOCK_MM
            if groups and groups[-1][0] == b["color"] and lo - groups[-1][2] < 0.5:
                groups[-1][2] = hi
            else:
                groups.append([b["color"], lo, hi])
        dets = []
        for i, (color, lo, hi) in enumerate(groups):
            lo, hi = max(lo, self.C0), min(hi, self.C1)
            if hi - lo <= 0.5:
                continue
            x0, x1 = (lo - self.C0) * self.scale, (hi - self.C0) * self.scale
            if self.direction < 0:
                x0, x1 = self.W - x1, self.W - x0
            dets.append(Detection(SIG[color], int(round((x0 + x1) / 2)), 104, int(round(x1 - x0)),
                                  int(round(BLOCK_MM * self.scale)), i, 50))
        return dets

    def wait_for_frame(self, after_seq, timeout):
        self.clock.sleep(1.0 / 60.0)
        self.seq += 1
        dets = self.render()
        frame = Frame(self.seq, self.clock.now(), self.W, self.H, dets)
        if self.modifier is not None:
            frame = self.modifier(self, frame)
            if frame is None:              # camera produced nothing within the timeout
                self.clock.sleep(timeout)
                return None
        self._latest = frame
        self.events.append(("frame", frame.seq))
        return frame

    def latest(self):
        return self._latest


class SimNav:
    def __init__(self, events, clock, world, fail_on=None, wrong_on=None, drop_hold_after=None):
        self.events, self.clock, self.world = events, clock, world
        self.fail_on, self.wrong_on, self.drop_hold_after = fail_on, wrong_on, drop_hold_after
        self.req = 0
        self.traveling = False
        self.station = None
        self.hold_checks = 0
        self.announcements = []

    def announce(self, state, **info):
        self.events.append(("nav", "announce:" + state))
        self.announcements.append(state)

    def stationary_ok(self):
        return True, ""

    def request_destination(self, color):
        self.req += 1
        self.events.append(("nav", "request:%s" % color))
        return self.req

    def wait_for_arrival(self, req, color, abort_check=None):
        self.traveling = True
        self.station = None
        self.clock.sleep(5.0)                     # driving
        self.traveling = False
        if self.fail_on == req:
            raise NavigationError("simulated navigation failure")
        if self.wrong_on == req:
            self.station = "blue"
            raise NavigationError("navigator reports station 'blue' but %r was requested" % color)
        self.station = color
        self.hold_checks = 0
        self.events.append(("nav", "arrived:%s" % color))

    def holding_ok(self, req, color):
        self.hold_checks += 1
        if self.drop_hold_after is not None and self.hold_checks > self.drop_hold_after:
            return False, "navigation heartbeat lost"
        return (self.station == color and not self.traveling), "not at station"

    def request_return_start(self):
        self.events.append(("nav", "return_start"))
        return None


class ScriptedKeys:
    def __init__(self, clock, press_at=None, key="s"):
        self.clock, self.press_at, self.key, self.done = clock, press_at, key, False

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def poll(self):
        if self.press_at is not None and not self.done and self.clock.now() >= self.press_at:
            self.done = True
            return self.key
        return None


def make_config(tmpdir, direction=1, **motor_overrides):
    cfgm = ConfigManager(path=os.path.join(tmpdir, "config.json"), autosave=False)
    m, c = cfgm.motor, cfgm.camera
    m.update(forward_deg_per_s=9.0, reverse_deg_per_s=10.0, forward_speed_trials=[9.0, 9.05],
             reverse_speed_trials=[10.0, 10.05], forward_overrun_deg=1.0, reverse_overrun_deg=1.0,
             eject_angle_deg=70.5)
    m.update(motor_overrides)
    c.update(red_signature=RED_SIG, yellow_signature=YELLOW_SIG, green_signature=GREEN_SIG,
             motion_axis="x", motion_direction=direction)
    for item in VERIFICATION_ITEMS:
        cfgm.mark(item, True, save=False)
    return cfgm


class Rig:
    """Everything wired together for one simulated run."""

    def __init__(self, colors, modifier=None, stuck=False, nav_kwargs=None, press_at=None,
                 cfg_overrides=None, state_path=None, answers=None, direction=-1):
        self.tmp = tempfile.mkdtemp()
        self.clock = VirtualClock()
        self.events = []
        self.cfgm = make_config(self.tmp, direction, **(cfg_overrides or {}))
        self.state = StateStore(path=state_path or os.path.join(self.tmp, "state.json"),
                                autosave=state_path is not None)
        self.world = World(self.clock, colors, stuck=stuck)
        self.driver = SimPWMDriver(clock=self.clock.now)
        self.motor = MotorController(self.cfgm, self.state, driver=self.driver, clock=self.clock.now,
                                     sleep=self.clock.sleep, log=lambda *a: None)
        self.world.motor = self.motor
        self.motor.connect()
        self.driver.listeners.append(self.world.on_pwm)
        self.driver.listeners.append(lambda ch, d: self.events.append(("pwm", d)))
        self.camera = SimCamera(self.world, self.clock, self.events, modifier, direction)
        self.nav = SimNav(self.events, self.clock, self.world, **(nav_kwargs or {}))
        self.driver.listeners.append(self._check_not_traveling)
        self.violations = []
        self.answers = list(answers) if answers is not None else None
        self.neutral = self.cfgm.motor["neutral_duty"]
        self.seq = DeliverySequencer(self.cfgm, self.motor, self.camera, self.nav, ask=self._ask,
                                     log=lambda msg: self.events.append(("log", msg)),
                                     keys_cm=lambda: ScriptedKeys(self.clock, press_at))
        self.stop_his = []
        orig_stop = self.motor.stop

        def stop_and_record(reason=""):
            ok = orig_stop(reason)
            self.stop_his.append(self.motor.est.hi)
            return ok
        self.motor.stop = stop_and_record

    def _ask(self, prompt):
        if self.answers:
            return self.answers.pop(0)
        return True

    def last_duty(self):
        return self.driver.writes[-1][2]

    def _check_not_traveling(self, channel, duty):
        if self.nav.traveling and duty != self.neutral:
            self.violations.append("motor commanded while navigating")

    def run(self, n=None, retract=True):
        n = len(self.world.blocks) if n is None else n
        return self.seq.run(n, retract=retract)


def compress(colors):
    return [c for i, c in enumerate(colors) if i == 0 or colors[i - 1] != c]


ALL_ARRANGEMENTS = [list(p) for n in (1, 2, 3) for p in itertools.product(COLORS, repeat=n)]


class TestArrangements(unittest.TestCase):
    def test_all_39_arrangements(self):
        self.assertEqual(len(ALL_ARRANGEMENTS), 39)          # 3 + 9 + 27
        for colors in ALL_ARRANGEMENTS:
            with self.subTest(colors=colors):
                rig = Rig(colors)
                result = rig.run()
                self.assertEqual(result["status"], "complete", result["message"])
                self.assertEqual(result["delivered"], len(colors))
                self.assertEqual(result["colors"], colors)
                self.assertEqual(result["trips"], compress(colors))
                self.assertEqual(rig.world.remaining, [], "blocks left on the platform")
                self.assertEqual(rig.last_duty(), rig.neutral)
                self.assertEqual(rig.violations, [])
                self.assertLessEqual(rig.world.max_angle, 90.0)
                self.assertLessEqual(max(rig.stop_his), rig.motor.forward_limit + 1e-6)
                self.assertTrue(rig.motor.home_verified)
                self.assertLess(abs(rig.world.angle), 6.0, "retraction ended far from home")

    def test_no_blocks_loaded_is_refused_without_motion(self):
        rig = Rig(["red"])
        writes_before = len(rig.driver.writes)
        result = rig.run(n=0)
        self.assertEqual(result["status"], "fault")
        self.assertIn("1, 2 or 3", result["message"])
        self.assertEqual(len(rig.driver.writes), writes_before)

    def test_block_already_visible_at_startup(self):
        rig = Rig(["yellow", "red", "red"])     # front block already fully in view
        result = rig.run()
        self.assertEqual(result["status"], "complete")
        first_req = next(i for i, e in enumerate(rig.events) if e == ("nav", "request:yellow"))
        moved_before = [e for e in rig.events[:first_req] if e[0] == "pwm" and e[1] != rig.neutral]
        self.assertEqual(moved_before, [], "piston moved although the block was already visible")

    def test_touching_same_colour_counted_individually(self):
        for colors in (["red", "red"], ["yellow", "yellow", "yellow"]):
            rig = Rig(colors)
            result = rig.run()
            self.assertEqual(result["delivered"], len(colors))
            self.assertEqual(result["trips"], [colors[0]])
            self.assertEqual(sum(1 for e in rig.events if e[0] == "nav" and e[1].startswith("request")), 1)


class TestCameraLogic(unittest.TestCase):
    def setUp(self):
        self.cfgm = make_config(tempfile.mkdtemp(), direction=1)
        self.an = BlockAnalyzer(self.cfgm.camera)

    def frame(self, *dets):
        return Frame(1, 0.0, 316, 208, [Detection(*d) for d in dets])

    def test_partial_blocks_rejected(self):
        h = 122
        cases = {
            "trailing edge cut": (RED_SIG, 40, 104, 80, h, 0, 1),           # 0..80 touches left edge
            "leading edge cut": (RED_SIG, 276, 104, 80, h, 0, 1),           # 236..316 touches right edge
            "top cut": (RED_SIG, 150, 60, 122, 120, 0, 1),                  # 0..120 vertically
            "short blob": (RED_SIG, 150, 104, 90, h, 0, 1),                 # 74 % of a block
        }
        for name, det in cases.items():
            with self.subTest(case=name):
                self.assertFalse(self.an.analyze(self.frame(det)).full)
        self.assertTrue(self.an.analyze(self.frame((RED_SIG, 150, 104, 122, h, 0, 1))).full)

    def test_merged_same_colour_blob_leading_block_full(self):
        an = self.an.analyze(self.frame((YELLOW_SIG, 120, 104, 240, 122, 0, 1)))   # 0..240, trailing clipped
        self.assertTrue(an.full)
        self.assertEqual(an.color, "yellow")

    def test_invalid_data_and_signature(self):
        self.assertIsNotNone(self.an.analyze(self.frame((RED_SIG, 100, 104, 0, 122, 0, 1))).error)
        det = BlockSequenceDetector(self.an, "first")
        f = self.frame((5, 150, 104, 122, 122, 0, 1))
        kinds = [det.update(self.an.analyze(f))[0] for _ in range(3)]
        self.assertIn("fault", kinds)

    def test_tracking_index_change_is_not_a_new_block(self):
        ref = self.an.analyze(self.frame((RED_SIG, 150, 104, 122, 122, 0, 1))).leading
        det = BlockSequenceDetector(self.an, "next", reference=ref)
        for i in range(10):     # same block, moving forward, new tracking index every frame
            kind, _ = det.update(self.an.analyze(self.frame((RED_SIG, 150 + i * 3, 104, 122, 122, i, 0))))
            self.assertEqual(kind, "none")


def _inject(at_seq_range, replacement):
    def modifier(cam, frame):
        if frame.seq in at_seq_range:
            return replacement(cam, frame)
        return frame
    return modifier


class TestFaults(unittest.TestCase):
    def find_unload_start(self, colors):
        """Frame seq at which the first unloading push begins (after first travel)."""
        rig = Rig(colors)
        rig.run()
        arrived = next(i for i, e in enumerate(rig.events) if e[0] == "nav" and e[1].startswith("arrived"))
        return next(e[1] for e in rig.events[arrived:] if e[0] == "frame")

    def test_false_detection_single_frame(self):
        start = self.find_unload_start(["red", "red", "yellow"])

        def fake(cam, frame):   # one spurious full yellow blob behind the leading block
            return frame._replace(blocks=list(frame.blocks) + [Detection(YELLOW_SIG, 100, 104, 122, 122, 9, 1)])
        rig = Rig(["red", "red", "yellow"], modifier=_inject(range(start + 20, start + 21), fake))
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["colors"], ["red", "red", "yellow"])

    def test_temporary_detection_loss(self):
        start = self.find_unload_start(["yellow", "red"])
        rig = Rig(["yellow", "red"], modifier=_inject(range(start + 10, start + 16),
                                                     lambda cam, f: f._replace(blocks=[])))
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["colors"], ["yellow", "red"])

    def test_camera_disconnection(self):
        def boom(cam, frame):
            raise CameraError("USB device lost")
        start = self.find_unload_start(["red", "yellow"])
        rig = Rig(["red", "yellow"], modifier=_inject(range(start + 5, 10 ** 6), boom))
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("camera", result["message"])
        self.assertEqual(rig.last_duty(), rig.neutral)
        self.assertIsNotNone(rig.motor.fault)

    def test_camera_silent_timeout(self):
        start = self.find_unload_start(["red", "yellow"])
        rig = Rig(["red", "yellow"], modifier=_inject(range(start + 5, 10 ** 6), lambda c, f: None))
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_invalid_signature(self):
        rig = Rig(["red"], modifier=lambda cam, f: f._replace(
            blocks=[d._replace(sig=5) for d in f.blocks]))
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("unrecognised signature", result["message"])
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_navigation_failure(self):
        rig = Rig(["red", "yellow"], nav_kwargs={"fail_on": 2})
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertEqual(result["delivered"], 1)
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_arrival_at_wrong_station(self):
        rig = Rig(["yellow"], nav_kwargs={"wrong_on": 1})
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("blue", result["message"])
        self.assertEqual(result["delivered"], 0)

    def test_navigation_contact_lost_while_unloading(self):
        rig = Rig(["red", "red"], nav_kwargs={"drop_hold_after": 30})
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("heartbeat lost", result["message"])
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_runtime_limit_when_next_block_never_appears(self):
        rig = Rig(["red", "yellow"], stuck=True)         # blocks never fall -> next never detected
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("travel limit", result["message"])
        self.assertLessEqual(rig.motor.est.hi, rig.motor.forward_limit + 1e-6)
        self.assertLessEqual(rig.world.max_angle, 90.0)

    def test_position_uncertainty(self):
        rig = Rig(["red", "yellow"], cfg_overrides={"max_position_uncertainty_deg": 3.0})
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("uncertainty", result["message"])
        self.assertFalse(rig.motor.estimate_valid)

    def test_final_block_uncertain(self):
        rig = Rig(["red"], cfg_overrides={"eject_angle_deg": 40.0})   # too short to push it off
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("manual confirmation", result["message"])
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_manual_stop_key(self):
        rig = Rig(["red", "yellow"], press_at=1000.0 + 3.0)
        result = rig.run()
        self.assertEqual(result["status"], "stopped")
        self.assertEqual(rig.last_duty(), rig.neutral)
        self.assertIsNotNone(rig.motor.fault)

    def test_ctrl_c(self):
        def interrupt(cam, frame):
            raise KeyboardInterrupt
        rig = Rig(["red", "yellow"], modifier=_inject(range(40, 10 ** 6), interrupt))
        with self.assertRaises(KeyboardInterrupt):
            rig.run()
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_missing_calibration_refused(self):
        rig = Rig(["red"], cfg_overrides={"forward_deg_per_s": None})
        writes = len(rig.driver.writes)
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("forward_deg_per_s", result["message"])
        self.assertEqual(len(rig.driver.writes), writes)

    def test_restart_with_uncertain_position(self):
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, "piston_state.json")
        with open(path, "w") as f:
            f.write('{"home_verified": true, "estimate_valid": true, "motion_in_progress": true}')
        state = StateStore(path=path)
        self.assertFalse(state.data["home_verified"])
        self.assertFalse(state.data["estimate_valid"])
        self.assertIsNotNone(state.data["fault"])
        rig = Rig(["red"], state_path=path)
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("fault latched", result["message"])

    def test_home_not_confirmed_refused(self):
        rig = Rig(["red"], answers=[False])
        writes = len(rig.driver.writes)
        result = rig.run()
        self.assertIn("home not confirmed", result["message"])
        self.assertEqual(len(rig.driver.writes), writes)


class TestOrderingAndLimits(unittest.TestCase):
    def test_stop_written_before_any_nonessential_work(self):
        for colors in (["red", "yellow", "red"], ["yellow", "yellow", "red"]):
            rig = Rig(colors)
            rig.run()
            running = False
            for e in rig.events:
                if e[0] == "pwm":
                    running = e[1] != rig.neutral
                elif e[0] in ("log", "nav"):
                    self.assertFalse(running, "%s happened while the motor was energised" % (e,))
            # the frame that triggered each detection is immediately followed by the neutral write
            for i, e in enumerate(rig.events):
                if e[0] == "log" and ("First block" in e[1] or "delivered at" in e[1]):
                    j = i - 1
                    while rig.events[j][0] != "pwm":
                        j -= 1
                    self.assertEqual(rig.events[j][1], rig.neutral)
                    self.assertEqual(rig.events[j - 1][0], "frame")

    def test_motor_never_moves_while_navigating(self):
        for colors in ALL_ARRANGEMENTS:
            rig = Rig(colors)
            rig.run()
            self.assertEqual(rig.violations, [])

    def test_cumulative_limit_not_reset_by_detections(self):
        rig = Rig(["red", "yellow", "red"])
        rig.run(retract=False)
        his = rig.stop_his
        self.assertEqual(his, sorted(his), "upper bound decreased between blocks")
        # Same arrangement with a smaller allowed stroke: must fault, never exceed the limit.
        rig2 = Rig(["red", "yellow", "red"], cfg_overrides={"max_extension_deg": 66.0,
                                                           "eject_angle_deg": 60.0})
        result = rig2.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("travel limit", result["message"])
        self.assertLessEqual(max(rig2.stop_his), rig2.motor.forward_limit + 1e-6)


class TestMotorAndRetraction(unittest.TestCase):
    def rig(self):
        r = Rig(["red"])
        r.motor.confirm_home()
        r.motor.arm("timed_motion")
        return r

    def run_until(self, r, direction, nominal_target):
        r.motor.start(direction)
        while r.motor.direction and r.motor.est.nominal < nominal_target:
            r.clock.sleep(0.01)
            r.motor.poll()
        r.motor.stop()

    def test_direction_change_has_neutral_and_delay(self):
        r = self.rig()
        r.motor.start(FORWARD, max_run_s=1.0)
        r.clock.sleep(0.5)
        r.motor.start(REVERSE, max_run_s=0.5)
        r.clock.sleep(0.5)
        r.motor.poll()
        w = r.driver.writes[-3:]
        self.assertEqual([d for _, _, d in w], [5780, 6100, 5780])
        self.assertEqual([d for _, _, d in r.driver.writes[-4:-3]], [5600])
        self.assertGreaterEqual(w[1][0] - w[0][0], r.cfgm.motor["direction_change_delay_s"] - 1e-9)

    def check_retraction(self, target):
        r = self.rig()
        self.run_until(r, FORWARD, target)
        extended = r.motor.est.nominal
        t0 = r.clock.now()
        code, msg = timed_retract(r.motor, NullKeys())
        reverse_time = r.clock.now() - t0
        delay = r.cfgm.motor["direction_change_delay_s"]
        self.assertLessEqual(reverse_time, extended / 10.0 + delay + 0.05, "reversed longer than needed")
        self.assertLess(reverse_time, 90.0 / 10.0, "blind 90-degree reverse")
        self.assertLess(abs(r.world.angle), 6.0)
        self.assertEqual(r.last_duty(), r.neutral)
        self.assertFalse(r.motor.home_verified, "home must be confirmed by a person/sensor")

    def test_partial_extension_then_retraction(self):
        self.check_retraction(30.0)

    def test_full_extension_then_retraction(self):
        self.check_retraction(80.0)

    def test_forward_limit_enforced(self):
        r = self.rig()
        r.motor.start(FORWARD)
        while r.motor.direction:
            r.clock.sleep(0.01)
            r.motor.poll()
        self.assertLessEqual(r.motor.est.hi, r.motor.forward_limit + 1e-6)
        with self.assertRaises(Exception):
            r.motor.start(FORWARD)

    def test_stop_failure_latches_fault(self):
        r = self.rig()
        r.motor.start(FORWARD, max_run_s=1.0)
        r.driver.fail_writes = True
        self.assertFalse(r.motor.stop())
        self.assertIn("PHYSICAL", r.motor.fault)



class ScriptKeysOnce:
    def __init__(self, key):
        self.key = key

    def poll(self):
        k, self.key = self.key, None
        return k


class TestDutyCycleRegression(unittest.TestCase):
    """The program must write exactly what worked by hand on channel 12."""

    def motor(self, **over):
        r = Rig(["red"])
        r.cfgm.motor.update(over)
        return r

    def test_startup_writes_only_neutral_5780_on_channel_12_at_50hz(self):
        r = Rig(["red"])
        self.assertEqual(r.driver.frequency, 50.0)
        self.assertEqual([(ch, d) for _, ch, d in r.driver.writes], [(12, 5780)])
        self.assertEqual(r.driver.read_duty(12), 5776)          # 12-bit quantisation
        self.assertTrue(r.motor.last_neutral_ok)

    def test_forward_neutral_reverse_exact_values(self):
        r = Rig(["red"])
        r.motor.confirm_home()
        r.motor.arm("timed_motion")
        r.motor.start(FORWARD, max_run_s=0.2)
        self.assertEqual(r.driver.writes[-1][1:], (12, 5600))
        self.assertEqual(r.driver.read_duty(12), 5600)
        r.motor.stop()
        self.assertEqual(r.driver.writes[-1][1:], (12, 5780))
        self.assertEqual(r.driver.read_duty(12), 5776)
        r.clock.sleep(1.0)
        r.motor.start(REVERSE, max_run_s=0.2)
        self.assertEqual(r.driver.writes[-1][1:], (12, 6100))
        self.assertEqual(r.driver.read_duty(12), 6096)
        r.motor.stop()
        self.assertEqual(r.driver.writes[-1][1:], (12, 5780))
        self.assertEqual({ch for _, ch, _ in r.driver.writes}, {12})

    def test_quantisation_helper_matches_library(self):
        for duty, expected in ((5600, 5600), (5780, 5776), (6100, 6096), (5, 0), (65535, 65535)):
            self.assertEqual(register_readback(duty), expected)

    def test_forward_below_and_reverse_above_neutral_accepted(self):
        r = Rig(["red"])
        self.assertEqual(r.cfgm.duty_problems(), [])
        r.cfgm.motor["forward_duty"] = 5790              # same register as neutral (361)
        self.assertTrue(any("same 12-bit" in p for p in r.cfgm.duty_problems()))
        r.cfgm.motor["forward_duty"] = 6000              # same side as reverse
        self.assertTrue(any("opposite sides" in p for p in r.cfgm.duty_problems()))

    def test_calibration_adjusts_in_correct_direction(self):
        cfg = dict(neutral_duty=5780, forward_duty=5600, reverse_duty=6100, duty_step=16, max_duty_offset=800)
        self.assertEqual(nudge_duty(cfg, FORWARD, faster=True)[0], 5584)    # away from neutral = lower
        self.assertEqual(nudge_duty(cfg, FORWARD, faster=False)[0], 5616)   # toward neutral = higher
        self.assertEqual(nudge_duty(cfg, REVERSE, faster=True)[0], 6116)
        self.assertEqual(nudge_duty(cfg, REVERSE, faster=False)[0], 6084)
        near = dict(cfg, forward_duty=5760)                                   # register 360, neutral 361
        self.assertEqual(nudge_duty(near, FORWARD, faster=False)[0], 5760)   # refused: would hit neutral
        far = dict(cfg, forward_duty=4980)
        self.assertEqual(nudge_duty(far, FORWARD, faster=True)[0], 4980)     # refused: beyond max offset

    def test_channel_change_takes_effect_immediately(self):
        r = Rig(["red"])
        apply_setting(r.cfgm, r.motor, "channel", 11)
        self.assertEqual(r.driver.writes[-2][1:], (12, 5780))     # neutral on the OLD channel first
        self.assertEqual(r.driver.writes[-1][1:], (11, 5780))     # then neutral on the new one
        self.assertFalse(r.cfgm.is_verified("pwm_channel"))
        apply_setting(r.cfgm, r.motor, "channel", 12)
        self.assertEqual(r.driver.writes[-1][1:], (12, 5780))

    def test_every_bounded_movement_ends_neutral(self):
        for keys, abort in ((NullKeys(), None), (ScriptKeysOnce("s"), None), (NullKeys(), lambda: "nav lost")):
            r = Rig(["red"])
            r.motor.confirm_home()
            r.motor.arm("timed_motion")
            run_bounded(r.motor, FORWARD, keys, max_run_s=0.3, abort_check=abort)
            self.assertEqual(r.driver.writes[-1][1:], (12, 5780))

    def test_exception_during_movement_writes_neutral(self):
        class Boom:
            def poll(self):
                raise KeyboardInterrupt
        r = Rig(["red"])
        r.motor.confirm_home()
        r.motor.arm("timed_motion")
        with self.assertRaises(KeyboardInterrupt):
            run_bounded(r.motor, FORWARD, Boom(), max_run_s=1.0)
        self.assertEqual(r.driver.writes[-1][1:], (12, 5780))

    def test_failed_neutral_is_a_physical_cutoff_fault(self):
        r = Rig(["red"])
        r.motor.confirm_home()
        r.motor.arm("timed_motion")
        r.motor.start(FORWARD, max_run_s=1.0)
        r.driver.fail_writes = True
        self.assertFalse(r.motor.stop())
        self.assertIn("PHYSICAL MOTOR CUTOFF", r.motor.fault)
        self.assertIn("PHYSICAL CUTOFF", r.motor.neutral_report())
        with self.assertRaises(MotorFault):
            r.motor.start(FORWARD, max_run_s=0.1)

    def test_neutral_readback_mismatch_is_a_fault(self):
        r = Rig(["red"])
        r.driver.read_duty = lambda ch: 5600            # register not holding neutral
        self.assertFalse(r.motor.stop())
        self.assertIn("CUTOFF", r.motor.fault)


def _fake_adafruit_modules(record):
    """Stand-ins for board / busio / adafruit_pca9685 that behave like the real library."""
    import sys
    import types

    class Channel:
        def __init__(self, idx):
            self.idx, self.off = idx, 0

        @property
        def duty_cycle(self):
            return self.off << 4

        @duty_cycle.setter
        def duty_cycle(self, value):
            record.append(("duty", self.idx, value))
            self.off = value >> 4

    class PCA9685:
        def __init__(self, i2c, address=0x40):
            record.append(("pca", i2c, address))
            self.channels = [Channel(i) for i in range(16)]
            self._f = None

        @property
        def frequency(self):
            return 50.028816598360656 if self._f == 50 else self._f

        @frequency.setter
        def frequency(self, hz):
            record.append(("frequency", hz))
            self._f = hz

    board = types.ModuleType("board")
    board.SCL, board.SDA = "SCL", "SDA"
    busio = types.ModuleType("busio")
    busio.I2C = lambda scl, sda: ("I2C", scl, sda)
    lib = types.ModuleType("adafruit_pca9685")
    lib.PCA9685 = PCA9685
    saved = {k: sys.modules.get(k) for k in ("board", "busio", "adafruit_pca9685")}
    sys.modules.update(board=board, busio=busio, adafruit_pca9685=lib)
    return saved


class TestRealDriverAgainstManualCommands(unittest.TestCase):
    """AdafruitPCA9685Driver must make the same library calls as the manual test."""

    def test_driver_matches_manual_python(self):
        import sys
        record = []
        saved = _fake_adafruit_modules(record)
        try:
            tmp = tempfile.mkdtemp()
            cfgm = make_config(tmp)
            state = StateStore(path=os.path.join(tmp, "s.json"), autosave=False)
            m = MotorController(cfgm, state, log=lambda *a: None)
            hz = m.connect()
            self.assertEqual(record[0], ("pca", ("I2C", "SCL", "SDA"), 0x40))
            self.assertEqual(record[1], ("frequency", 50.0))
            self.assertAlmostEqual(hz, 50.028816598360656)
            self.assertEqual(record[2], ("duty", 12, 5780))
            self.assertEqual(m.readback(), 5776)
            m.confirm_home()
            m.arm("timed_motion")
            m.start(FORWARD, max_run_s=0.05)
            m.stop()
            m.last_stop_time = -1e9
            m.start(REVERSE, max_run_s=0.05)
            m.stop()
            duties = [r[1:] for r in record if r[0] == "duty"]
            self.assertEqual(duties, [(12, 5780), (12, 5600), (12, 5780), (12, 6100), (12, 5780)])
        finally:
            for k, v in saved.items():
                if v is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = v


V1_CONFIG = {
    "schema_version": 1,
    "motor": {"i2c_bus": 1, "i2c_address": 64, "channel": 12, "target_frequency_hz": 50.0,
              "neutral_us": 1762, "forward_us": 1708, "reverse_us": 1859, "step_us": 5,
              "max_offset_from_neutral_us": 200, "jog_duration_s": 0.3, "calibration_max_run_s": 20.0,
              "forward_deg_per_s": 12.0, "reverse_deg_per_s": 11.0, "forward_speed_trials": [12.0],
              "forward_overrun_deg": 2.0, "eject_angle_deg": 70.0, "max_extension_deg": 90.0},
    "camera": {"red_signature": 1, "yellow_signature": 3, "motion_axis": "x", "motion_direction": -1,
               "edge_clearance_px": 3, "min_extent_ratio": 0.88},
    "navigation": {"request_topic": "/target_color", "nav_status_topic": "/nav_status",
                   "unload_status_topic": "/unload_status", "heartbeat_timeout_s": 3.0, "mode": "standalone"},
    "verification": {k: {"ok": True, "waived": False, "when": "x", "note": ""} for k in (
        "i2c_communication", "pwm_frequency_software", "pwm_waveform", "motor_battery_voltage",
        "common_ground", "mc29_signal_spec", "physical_cutoff", "pwm_channel", "neutral_stops_motor",
        "forward_direction", "reverse_direction", "stop_reliable", "forward_speed",
        "camera_signatures", "camera_motion", "camera_full_visibility")},
}


class TestMigration(unittest.TestCase):
    def test_v1_config_migrates(self):
        import json
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, "config.json")
        with open(path, "w") as f:
            json.dump(V1_CONFIG, f)
        cm = ConfigManager(path=path)
        m, c, v = cm.motor, cm.camera, cm.data["verification"]
        self.assertTrue(cm.migration_notes)
        self.assertTrue(os.path.exists(path + ".v1-backup"))
        self.assertEqual((m["channel"], m["forward_duty"], m["neutral_duty"], m["reverse_duty"]),
                         (12, 5600, 5780, 6100))
        self.assertEqual(m["target_frequency_hz"], 50.0)
        for legacy in ("neutral_us", "forward_us", "reverse_us", "step_us", "max_offset_from_neutral_us"):
            self.assertNotIn(legacy, m)
        self.assertEqual((m["i2c_bus"], m["i2c_address"], m["max_extension_deg"]), (1, 64, 90.0))
        self.assertIsNone(m["forward_deg_per_s"])
        self.assertIsNone(m["eject_angle_deg"])
        self.assertEqual(m["jog_duration_s"], 1.0)
        # camera calibration preserved, green added but NOT guessed
        self.assertEqual((c["red_signature"], c["yellow_signature"], c["motion_axis"], c["motion_direction"]),
                         (1, 3, "x", -1))
        self.assertEqual((c["edge_clearance_px"], c["min_extent_ratio"]), (3, 0.88))
        self.assertEqual(c["green_signature"], 2)        # team-trained default
        for kept in ("camera_signatures", "camera_motion", "camera_full_visibility", "i2c_communication",
                     "pwm_frequency_software", "common_ground", "physical_cutoff"):
            self.assertTrue(cm.is_verified(kept), kept)
        for reset in ("pwm_waveform", "motor_battery_voltage", "pwm_channel", "neutral_stops_motor",
                      "forward_direction", "reverse_direction", "stop_reliable", "forward_speed"):
            self.assertFalse(cm.is_verified(reset), reset)
        self.assertNotIn("camera_green_signature", v)    # default value, not a passed live check
        self.assertEqual(cm.navigation["request_topic"], "/target_color")
        # saved, and a second load is a no-op
        again = ConfigManager(path=path)
        self.assertEqual(again.migration_notes, [])
        self.assertEqual(again.motor["neutral_duty"], 5780)

    def test_v2_config_gets_green_default_and_keeps_everything(self):
        import json
        v2, _ = migrate(V1_CONFIG)
        v2["schema_version"] = 2
        v2["camera"]["green_signature"] = None
        v2["verification"]["forward_speed"] = {"ok": True, "waived": False, "when": "x", "note": ""}
        v2["motor"]["forward_deg_per_s"] = 9.5
        tmp = tempfile.mkdtemp()
        path = os.path.join(tmp, "config.json")
        with open(path, "w") as f:
            json.dump(v2, f)
        cm = ConfigManager(path=path)
        self.assertTrue(os.path.exists(path + ".v2-backup"))
        self.assertEqual(cm.camera["green_signature"], 2)
        self.assertEqual((cm.camera["red_signature"], cm.camera["yellow_signature"]), (1, 3))
        self.assertEqual(cm.motor["forward_deg_per_s"], 9.5)     # v2 calibration NOT reset
        self.assertTrue(cm.is_verified("forward_speed"))
        self.assertEqual(cm.data["schema_version"], 3)

    def test_recalibrated_green_is_never_overwritten(self):
        v2, _ = migrate(V1_CONFIG)
        v2["schema_version"] = 2
        v2["camera"]["green_signature"] = 4
        new, notes = migrate(v2)
        self.assertEqual(new["camera"]["green_signature"], 4)

    def test_fresh_defaults(self):
        cm = ConfigManager(path=os.path.join(tempfile.mkdtemp(), "config.json"))
        self.assertEqual((cm.camera["red_signature"], cm.camera["green_signature"],
                          cm.camera["yellow_signature"]), (1, 2, 3))
        self.assertEqual(cm.duty_problems(), [])

    def test_migration_pure_function_idempotent(self):
        new, notes = migrate(V1_CONFIG)
        self.assertTrue(notes)
        self.assertEqual(migrate(new)[1], [])



# ==========================================================================
# QUICK DEMO MODE (continuous motion while scanning the camera)
# ==========================================================================
import quick_demo as QD
import motor_test as MT


def slow_end(angle):
    """Crank slows down in the last part of the stroke (position-dependent speed)."""
    return 0.55 if angle > 50 else 1.0


class SimPollCamera(SimCamera):
    """Pixy2 stand-in for nonblocking polling: latest() produces a new frame only when 1/60 s of
    (virtual) time has passed, like a real 60 fps camera. A modifier returning None = no new frame."""

    def __init__(self, *a, **kw):
        SimCamera.__init__(self, *a, **kw)
        self._last_t = -1.0

    def latest(self):
        now = self.clock.now()
        if now - self._last_t >= 1.0 / 60.0 - 1e-9:
            self._last_t = now
            self.seq += 1
            frame = Frame(self.seq, now, self.W, self.H, self.render())
            if self.modifier is not None:
                frame = self.modifier(self, frame)
            if frame is not None:
                self._latest = frame
                self.events.append(("frame", frame.seq))
        return self._latest


class DemoRig:
    def __init__(self, colors, travel="default", dry_run=False, modifier=None, nav_kwargs=None,
                 press_at=None, speed_fn=None, regions=None, profiles=None, answers=None, stuck=False):
        self.tmp = tempfile.mkdtemp()
        self.clock = VirtualClock()
        self.events = []
        self.cfgm = make_config(self.tmp, -1)
        self.dcfg = QD.DemoConfig(path=os.path.join(self.tmp, "demo_config.json"),
                                  main_config_path=os.path.join(self.tmp, "none.json"), autosave=False)
        if regions:
            self.dcfg.data["regions"].update(regions)
        if profiles:
            for region, prof in profiles.items():
                self.dcfg.data["profiles"][region].update(prof)
        if travel == "default":
            travel = {"forward_budget_s": 4.0, "final_eject_s": 1.9}     # verified on the simulated crank
        if travel:
            self.dcfg.travel.update(travel)
        self.state = QD.DemoState(path=os.path.join(self.tmp, "demo_state.json"), autosave=False)
        self.world = World(self.clock, colors, stuck=stuck, speed_fn=speed_fn)
        self.world.TRUE_FWD = 20.0                    # simulated crank: 20 deg/s at the forward duties
        self.driver = None if dry_run else SimPWMDriver(clock=self.clock.now)
        self.motor = QD.DemoMotor(self.dcfg, self.state, driver=self.driver, dry_run=dry_run,
                                  clock=self.clock.now, sleep=self.clock.sleep, log=lambda *a: None)
        self.motor.connect()
        drv = self.motor.driver
        drv.listeners.append(lambda ch, d: self.events.append(("pwm", d)))
        if not dry_run:
            drv.listeners.append(self.world.on_pwm)
        self.camera = SimPollCamera(self.world, self.clock, self.events, modifier, -1)
        self.nav = SimNav(self.events, self.clock, self.world, **(nav_kwargs or {}))
        drv.listeners.append(self._check_not_traveling)
        self.violations = []
        self.answers = list(answers) if answers is not None else None
        self.seq = QD.DemoSequencer(self.dcfg, self.cfgm.camera, self.motor, self.camera, self.nav,
                                    ask=self._ask, log=lambda m: self.events.append(("log", m)),
                                    keys_cm=lambda: ScriptedKeys(self.clock, press_at),
                                    dry_run=dry_run, sleep=self.clock.sleep)
        self.state.confirm_home()

    def _ask(self, prompt):
        if self.answers:
            return self.answers.pop(0)
        return True

    def _check_not_traveling(self, ch, duty):
        if self.nav.traveling and duty != 5780:
            self.violations.append("motor commanded while navigating")

    def run(self, n=None):
        return self.seq.run(len(self.world.blocks) if n is None else n)


def runs_end_in_neutral(rig):
    writes = [d for _, _, d in rig.driver.writes]
    return writes[-1] == 5780


class TestQuickDemo(unittest.TestCase):
    def test_all_39_arrangements_continuous(self):
        self.assertEqual(len(ALL_ARRANGEMENTS), 39)
        for colors in ALL_ARRANGEMENTS:
            with self.subTest(colors=colors):
                rig = DemoRig(colors)
                result = rig.run()
                self.assertEqual(result["status"], "complete", result["message"])
                self.assertEqual(result["colors"], colors)
                self.assertEqual(result["trips"], compress(colors))
                self.assertEqual(rig.world.remaining, [])
                self.assertEqual(rig.violations, [])
                self.assertTrue(runs_end_in_neutral(rig))
                for direction, written, target, actual, outcome in rig.motor.runs:
                    self.assertLessEqual(actual, QD.MAX_CONTINUOUS_MOTOR_TIME + 0.006)
                    self.assertIn(outcome, ("detected", "target"))
                self.assertLessEqual(rig.state.data["fwd_time_s"], 4.0 + 1e-6)
                self.assertLessEqual(rig.world.max_angle, 90.0)
                self.assertFalse(result["simulated"])

    def test_motor_runs_continuously_while_camera_is_scanned(self):
        rig = DemoRig(["red", "green", "yellow"])
        rig.run()
        running, frames_while_running, runs = False, 0, []
        for e in rig.events:
            if e[0] == "pwm":
                if e[1] == 5780 and running:
                    runs.append(frames_while_running)
                running = e[1] != 5780
                frames_while_running = 0 if running and frames_while_running == 0 else frames_while_running
            elif e[0] == "frame" and running:
                frames_while_running += 1
            elif e[0] in ("log", "nav"):
                self.assertFalse(running, "%s while the motor was energised" % (e,))
        self.assertTrue(runs)
        self.assertTrue(all(n >= 10 for n in runs), "camera frames read during each continuous run: %s" % runs)
        # each run is ONE forward write followed by ONE neutral (no start/stop between frames)
        for direction, written, target, actual, outcome in rig.motor.runs:
            self.assertEqual(written, [5600])

    def test_neutral_written_immediately_on_detection(self):
        rig = DemoRig(["yellow", "red"])
        rig.run()
        detected_runs = [r for r in rig.motor.runs if r[4] == "detected"]
        self.assertTrue(detected_runs)
        for i, e in enumerate(rig.events):
            if e[0] == "pwm" and e[1] == 5780 and i > 0 and rig.events[i - 1][0] == "frame":
                break
        else:
            self.fail("no neutral directly after a detection frame")
        for i, e in enumerate(rig.events):
            if e[0] == "log" and ("First block" in e[1] or "delivered at" in e[1]):
                j = i - 1
                while rig.events[j][0] != "pwm":
                    j -= 1
                self.assertEqual(rig.events[j][1], 5780)
                self.assertEqual(rig.events[j - 1][0], "frame")

    def test_repeated_colours_single_trip(self):
        for colors in (["red", "red", "red"], ["green", "green", "green"], ["yellow", "yellow"]):
            rig = DemoRig(colors)
            result = rig.run()
            self.assertEqual(result["status"], "complete", result["message"])
            self.assertEqual(result["trips"], [colors[0]])

    def test_duty_follows_estimated_crank_position_without_stopping(self):
        regions = {"middle_starts_at_s": 1.0, "end_starts_at_s": 2.0}
        profiles = {"middle": {"forward_duty": 5616}, "end": {"forward_duty": 5568}}
        rig = DemoRig(["yellow", "green", "red"], regions=regions, profiles=profiles, speed_fn=slow_end)
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        changed = [r for r in rig.motor.runs if len(r[1]) > 1]
        self.assertTrue(changed, "expected a run whose duty changed while moving")
        for direction, written, target, actual, outcome in changed:
            self.assertNotIn(5780, written)                 # no neutral between region duties
        all_written = [d for r in rig.motor.runs for d in r[1]]
        self.assertIn(5616, all_written)
        self.assertIn(5568, all_written)

    def test_timeout_latches_and_never_restarts(self):
        rig = DemoRig(["red", "yellow"], stuck=True)       # next block never appears
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("TIMEOUT", result["message"])
        last = rig.motor.runs[-1]
        self.assertEqual(last[4], "timeout")
        self.assertLessEqual(last[3], QD.MAX_CONTINUOUS_MOTOR_TIME + 0.006)
        self.assertEqual(rig.driver.writes[-1][2], 5780)
        n = len(rig.driver.writes)
        with self.assertRaises(QD.DemoFault):
            rig.motor.run(FORWARD, target_s=0.2, enforce_budget=False)
        self.assertEqual(len(rig.driver.writes), n)          # nothing written until ACK
        rig.state.update(fault=None)                         # operator ACK
        rig.motor.run(FORWARD, target_s=0.2, enforce_budget=False)

    def test_travel_budget_not_reset_by_blocks_or_stations(self):
        rig = DemoRig(["red", "yellow", "green"], travel={"forward_budget_s": 1.5, "final_eject_s": 1.0})
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("budget", result["message"])
        self.assertLessEqual(rig.state.data["fwd_time_s"], 1.5 + 0.006)
        self.assertGreaterEqual(len(result["trips"]), 2)
        self.assertEqual(rig.driver.writes[-1][2], 5780)

    def test_final_ejection_refused_beyond_budget(self):
        rig = DemoRig(["red"], travel={"forward_budget_s": 2.0, "final_eject_s": 1.9})
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("remaining forward travel budget", result["message"])

    def test_camera_stall_stops_motor_without_waiting(self):
        def stall(cam, frame):
            return frame if cam.seq < 20 else None
        rig = DemoRig(["red", "yellow"], modifier=stall)
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("no new camera frame", result["message"])
        self.assertLess(rig.motor.runs[-1][3], 1.0)          # stopped at ~0.5 s, long before 3 s
        self.assertEqual(rig.driver.writes[-1][2], 5780)

    def test_faults_in_demo(self):
        def boom(cam, frame):
            if cam.seq > 30:
                raise CameraError("USB device lost")
            return frame
        cases = [
            (dict(modifier=lambda cam, f: f._replace(blocks=[d._replace(sig=5) for d in f.blocks])), "unrecognised"),
            (dict(nav_kwargs={"fail_on": 1}), "navigation"),
            (dict(nav_kwargs={"wrong_on": 1}), "blue"),
            (dict(nav_kwargs={"drop_hold_after": 20}), "heartbeat lost"),
            (dict(modifier=boom), "camera"),
        ]
        for kwargs, text in cases:
            with self.subTest(text=text):
                rig = DemoRig(["red", "yellow"], **kwargs)
                result = rig.run()
                self.assertEqual(result["status"], "fault", result["message"])
                self.assertIn(text, result["message"])
                self.assertEqual(rig.driver.writes[-1][2], 5780)

    def test_temporary_detection_loss_is_not_ejection(self):
        def blank(cam, frame):
            return frame._replace(blocks=[]) if 25 <= cam.seq <= 35 else frame
        rig = DemoRig(["green", "red"], modifier=blank)
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["colors"], ["green", "red"])

    def test_stop_key(self):
        rig = DemoRig(["red", "yellow"], press_at=1000.0 + 6.0)
        result = rig.run()
        self.assertEqual(result["status"], "stopped")
        self.assertEqual(rig.driver.writes[-1][2], 5780)
        self.assertIsNotNone(rig.motor.fault)

    def test_ctrl_c_writes_neutral(self):
        def interrupt(cam, frame):
            if cam.seq > 15:
                raise KeyboardInterrupt
            return frame
        rig = DemoRig(["red", "yellow"], modifier=interrupt)
        with self.assertRaises(KeyboardInterrupt):
            rig.run()
        self.assertEqual(rig.driver.writes[-1][2], 5780)

    def test_neutral_failure_latches_disconnect_fault(self):
        rig = DemoRig(["red"])
        rig.driver.read_duty = lambda ch: 5600
        with self.assertRaises(QD.DemoFault):
            rig.motor.run(FORWARD, target_s=0.2, enforce_budget=False)
        self.assertIn("DISCONNECT MOTOR POWER", rig.motor.fault)
        self.assertTrue(rig.state.data["moving"])

    def test_restart_during_movement(self):
        path = os.path.join(tempfile.mkdtemp(), "demo_state.json")
        with open(path, "w") as f:
            f.write('{"moving": true, "home_verified": true, "position_known": true}')
        st = QD.DemoState(path=path)
        self.assertIsNotNone(st.data["fault"])
        self.assertFalse(st.data["position_known"])
        self.assertFalse(st.data["home_verified"])

    def test_powered_demo_disabled_until_travel_values_entered(self):
        rig = DemoRig(["red"], travel=None)
        self.assertTrue(rig.dcfg.readiness_problems())
        n = len(rig.driver.writes)
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("forward_budget_s", result["message"])
        self.assertEqual(len(rig.driver.writes), n)

    def test_home_must_be_confirmed(self):
        rig = DemoRig(["red"])
        rig.state.update(home_verified=False)
        self.assertIn("home not confirmed", rig.run()["message"])

    def test_no_automatic_retraction(self):
        rig = DemoRig(["red", "green"])
        rig.run()
        self.assertFalse(any(r[0] == REVERSE for r in rig.motor.runs))

    def test_dry_run_needs_no_travel_values_and_never_energises(self):
        for colors in (["red", "green", "yellow"], ["green", "green"], ["yellow"]):
            tmp = tempfile.mkdtemp()
            clock = VirtualClock()
            d = QD.DemoConfig(path=os.path.join(tmp, "d.json"), autosave=False)     # nothing entered
            self.assertTrue(d.readiness_problems())
            st = QD.DemoState(path=os.path.join(tmp, "s.json"), autosave=False)
            m = QD.DemoMotor(d, st, dry_run=True, clock=clock.now, sleep=clock.sleep, log=lambda *a: None)
            m.connect()
            self.assertIsInstance(m.driver, QD.DryRunDriver)
            cam = QD.KeyboardCamera(colors, d.data["camera"], m.position_s)
            events = []
            nav = SimNav(events, clock, None)
            seq = QD.DemoSequencer(d, make_config(tmp, -1).camera, m, cam, nav, ask=lambda p: True,
                                   log=lambda msg: events.append(msg), keys_cm=lambda: ScriptedKeys(clock),
                                   dry_run=True, sleep=clock.sleep)
            st.confirm_home()
            result = seq.run(len(colors))
            self.assertEqual(result["status"], "complete", result["message"])
            self.assertTrue(result["simulated"])
            self.assertIn("SIMULATED", result["message"])
            self.assertEqual(result["trips"], compress(colors))


class TestQuickDemoConfig(unittest.TestCase):
    def new(self):
        return QD.DemoConfig(path=os.path.join(tempfile.mkdtemp(), "d.json"), autosave=False)

    def test_defaults_prepopulated(self):
        d = self.new()
        self.assertEqual((d.hw["i2c_bus"], d.hw["i2c_address"], d.hw["channel"], d.hw["frequency_hz"],
                          d.hw["neutral_duty"]), (1, 0x40, 12, 50, 5780))
        for r in QD.REGIONS:
            self.assertEqual(d.data["profiles"][r], {"forward_duty": 5600, "reverse_duty": 6100})
        c = d.data["camera"]
        self.assertEqual((c["red_signature"], c["green_signature"], c["yellow_signature"],
                          c["motion_axis"], c["motion_direction"]), (1, 2, 3, "x", -1))
        self.assertEqual(QD.MAX_CONTINUOUS_MOTOR_TIME, 3.0)
        self.assertFalse(d.data["retraction"]["auto_retract_enabled"])
        self.assertIsNone(d.travel["forward_budget_s"])                 # never invented
        self.assertIsNone(d.travel["final_eject_s"])

    def test_shipped_demo_config_matches_defaults(self):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "demo_config.json")
        if os.path.exists(path):
            import json
            with open(path) as f:
                self.assertEqual(json.load(f), json.loads(json.dumps(QD.DEFAULT_DEMO_CONFIG)))

    def test_direct_entry_enables_powered_demo(self):
        d = self.new()
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(QD.apply_set_args(["forward_budget_s=4.0", "final_eject_s=1.5"], d))
        self.assertEqual(d.readiness_problems(), [])
        d.set_value("forward_duty", "5584")                               # all regions at once
        self.assertEqual({d.data["profiles"][r]["forward_duty"] for r in QD.REGIONS}, {5584})
        d.set_value("profiles.end.forward_duty", "5568")
        self.assertEqual(d.data["profiles"]["end"]["forward_duty"], 5568)

    def test_invalid_entries_refused_and_not_saved(self):
        d = self.new()
        for key, value in (("final_eject_s", "3.5"), ("forward_duty", "6100"), ("reverse_duty", "5600"),
                           ("forward_budget_s", "-1"), ("no_such_key", "1")):
            with self.subTest(key=key):
                with self.assertRaises(ValueError):
                    d.set_value(key, value)
        self.assertIsNone(d.travel["final_eject_s"])
        self.assertEqual(d.data["profiles"]["beginning"]["forward_duty"], 5600)

    def test_old_step_based_file_upgraded(self):
        import json
        old = json.loads(json.dumps(QD.DEFAULT_DEMO_CONFIG))
        old.pop("schema")
        old.pop("travel")
        old["profiles"] = {r: {"forward_duty": 5584, "forward_pulse_s": 0.25, "reverse_duty": 6100,
                               "reverse_pulse_s": 0.25} for r in QD.REGIONS}
        old["regions"] = {"middle_starts_at_step": 5, "end_starts_at_step": None}
        old["limits"] = {"max_forward_steps": 20, "max_forward_time_s": 4.2, "final_eject_step": 18,
                         "max_reverse_steps": None, "max_reverse_time_s": None}
        path = os.path.join(tempfile.mkdtemp(), "demo_config.json")
        with open(path, "w") as f:
            json.dump(old, f)
        d = QD.DemoConfig(path=path)
        self.assertEqual(d.travel["forward_budget_s"], 4.2)
        self.assertIsNone(d.travel["final_eject_s"])                      # cannot be converted
        self.assertEqual(d.data["profiles"]["beginning"], {"forward_duty": 5584, "reverse_duty": 6100})
        self.assertNotIn("limits", d.data)
        self.assertTrue(d.notes)

    def test_seeded_from_existing_config_json(self):
        import json
        tmp = tempfile.mkdtemp()
        cfg = json.loads(json.dumps(V1_CONFIG))
        cfg["camera"]["yellow_signature"] = 4
        with open(os.path.join(tmp, "config.json"), "w") as f:
            json.dump(cfg, f)
        d = QD.DemoConfig(path=os.path.join(tmp, "demo_config.json"), autosave=False)
        self.assertEqual(d.data["camera"]["yellow_signature"], 4)
        self.assertEqual(d.data["camera"]["red_signature"], 1)

    def test_duty_validation(self):
        d = self.new()
        self.assertIsNone(d.duty_problem(FORWARD, 5600))
        self.assertIsNone(d.duty_problem(REVERSE, 6100))
        self.assertIsNotNone(d.duty_problem(FORWARD, 6100))
        self.assertIsNotNone(d.duty_problem(REVERSE, 5600))
        self.assertIsNotNone(d.duty_problem(FORWARD, 5790))
        self.assertIsNotNone(d.duty_problem(FORWARD, 4000))
        self.assertIsNotNone(d.duration_problem(3.01))
        self.assertIsNone(d.duration_problem(3.0))


class TestMotorTestConsole(unittest.TestCase):
    def setup(self, travel=None):
        tmp = tempfile.mkdtemp()
        clock = VirtualClock()
        d = QD.DemoConfig(path=os.path.join(tmp, "d.json"), autosave=False)
        if travel:
            d.travel.update(travel)
        st = QD.DemoState(path=os.path.join(tmp, "s.json"), autosave=False)
        drv = SimPWMDriver(clock=clock.now)
        m = QD.DemoMotor(d, st, driver=drv, clock=clock.now, sleep=clock.sleep, log=lambda *a: None)
        m.connect()
        return d, st, m, drv

    def run_console(self, lines, **kw):
        d, st, m, drv = self.setup(**kw)
        out = []
        it = iter(lines + ["q"])
        MT.console(d, m, input_fn=lambda prompt: next(it), out=out.append,
                   keys_cm=lambda: ScriptedKeys(VirtualClock()))
        return drv.writes, "\n".join(out), st

    def test_parse(self):
        self.assertEqual(MT.parse("f 5600 0.25"), ("f", [5600, 0.25]))
        self.assertEqual(MT.parse("r 6100 0.25"), ("r", [6100, 0.25]))
        self.assertEqual(MT.parse("s"), ("s", []))
        with self.assertRaises(ValueError):
            MT.parse("f 5600")

    def test_free_mode_commands(self):
        writes, out, st = self.run_console(["mode free", "y", "f 5600 0.25", "r 6100 0.25", "s"])
        self.assertEqual([d for _, _, d in writes], [5780, 5600, 5780, 6100, 5780, 5780, 5780])
        self.assertTrue(all(ch == 12 for _, ch, _ in writes))
        on = writes[2][0] - writes[1][0]
        self.assertAlmostEqual(on, 0.25, delta=0.006)           # continuous for the requested time
        self.assertFalse(st.data["position_known"])

    def test_invalid_values_refused(self):
        writes, out, st = self.run_console(["mode free", "y", "f 6100 0.25", "r 5600 0.25", "f 5600 3.5",
                                            "f 4000 0.25"])
        self.assertEqual([d for _, _, d in writes], [5780, 5780])
        self.assertEqual(out.count("REFUSED"), 4)

    def test_attached_mode_enforces_time_budget(self):
        writes, out, st = self.run_console(["mode attached", "home", "y", "f 5600 0.25", "f 5600 0.25",
                                            "f 5600 0.25"], travel={"forward_budget_s": 0.6})
        self.assertEqual([d for _, _, d in writes].count(5600), 2)
        self.assertIn("budget", out)

    def test_attached_without_budget_needs_explicit_yes(self):
        writes, out, st = self.run_console(["mode attached", "f 5600 0.25", "no"])
        self.assertNotIn(5600, [d for _, _, d in writes])
        self.assertIn("UNPROTECTED", out)


class TestProtocol(unittest.TestCase):
    def status(self, **kw):
        base = {"state": P.UNL_READY_TO_TRAVEL, "next_req": 5, "destination": "red", "motor_stopped": True}
        base.update(kw)
        return base

    def test_request_gate(self):
        g = P.RequestGate(heartbeat_timeout_s=2.0)
        req = {"cmd": P.CMD_GOTO, "req": 5, "color": "red"}
        now = 100.0
        self.assertEqual(g.evaluate(req, None, None, False, False, now)[0], "reject")
        self.assertEqual(g.evaluate(req, self.status(), 90.0, False, False, now)[0], "reject")      # stale heartbeat
        self.assertEqual(g.evaluate(req, self.status(motor_stopped=False), now, False, False, now)[0], "reject")
        self.assertEqual(g.evaluate(req, self.status(state=P.UNL_UNLOADING), now, False, False, now)[0], "reject")
        self.assertEqual(g.evaluate(req, self.status(next_req=4), now, False, False, now)[0], "reject")
        self.assertEqual(g.evaluate(req, self.status(destination="yellow"), now, False, False, now)[0], "reject")
        self.assertEqual(g.evaluate(req, self.status(), now, True, False, now)[0], "reject")        # busy
        self.assertEqual(g.evaluate(req, self.status(), now, False, False, now)[0], "accept")
        self.assertEqual(g.evaluate(req, self.status(), now, False, False, now)[0], "reack")       # duplicate
        old = {"cmd": P.CMD_GOTO, "req": 3, "color": "red"}
        self.assertEqual(g.evaluate(old, self.status(next_req=3), now, False, False, now)[0], "stale")

    def test_encode_decode(self):
        d = P.decode(P.goto_msg(7, "yellow"))
        self.assertEqual((d["cmd"], d["req"], d["color"]), ("goto", 7, "yellow"))
        self.assertIsNone(P.decode("red"))

    def test_standalone_wrong_station(self):
        answers = iter(["yellow"])
        nav = StandaloneNavigation(input_fn=lambda prompt: next(answers), out=lambda *a: None)
        req = nav.request_destination("red")
        with self.assertRaises(NavigationError):
            nav.wait_for_arrival(req, "red")



# ==========================================================================
# ROS 2 handshake test with an in-process FAKE rclpy (only when real rclpy is absent)
# ==========================================================================
def _install_fake_ros():
    """Minimal stand-ins for rclpy / std_msgs / irobot_create_msgs so both ROS programs
    can be exercised together in one process. Actions 'succeed' after a short delay
    unless FAKE.fail_label matches."""
    import sys
    import threading
    import time as _time
    import types

    class Bus:
        subs = {}
        lock = threading.Lock()
        fail_label = None
        timers = []
        params = {}
        gen = 0           # test generation: nodes from earlier tests are muted

    def mod(name):
        m = types.ModuleType(name)
        sys.modules[name] = m
        return m

    class String:
        def __init__(self):
            self.data = ""

    class Odometry:
        pass

    class GoalStatus:
        STATUS_UNKNOWN, STATUS_SUCCEEDED, STATUS_CANCELED, STATUS_ABORTED = 0, 4, 5, 6

    class Future:
        def __init__(self):
            self._cbs, self._result, self._done = [], None, False

        def set(self, value):
            self._result, self._done = value, True
            for cb in self._cbs:
                cb(self)

        def result(self):
            return self._result

        def add_done_callback(self, cb):
            if self._done:
                cb(self)
            else:
                self._cbs.append(cb)

    def make_action(name):
        class Goal:
            pass
        return type(name, (), {"Goal": Goal})

    class Logger:
        def info(self, m): pass
        def warn(self, m): pass
        def error(self, m): pass

    class Param:
        def __init__(self, v):
            self.value = v

    class Publisher:
        def __init__(self, topic):
            self.topic = topic
            self.gen = Bus.gen

        def publish(self, msg):
            if self.gen != Bus.gen:
                return
            with Bus.lock:
                cbs = list(Bus.subs.get(self.topic, []))
            for cb in cbs:
                cb(msg)

    class Node:
        def __init__(self, name):
            self._params = {}

        def declare_parameter(self, n, v):
            self._params[n] = Bus.params.get(n, v)

        def get_parameter(self, n):
            return Param(self._params[n])

        def get_logger(self):
            return Logger()

        def create_publisher(self, t, topic, q):
            return Publisher(topic)

        def create_subscription(self, t, topic, cb, q):
            with Bus.lock:
                Bus.subs.setdefault(topic, []).append(cb)

        def create_timer(self, period, cb):
            stop = threading.Event()

            def loop():
                while not stop.wait(period):
                    cb()
            threading.Thread(target=loop, daemon=True).start()
            Bus.timers.append(stop)
            return stop

        def destroy_node(self):
            pass

    class ActionClient:
        def __init__(self, node, kind, name):
            self.name = name

        def wait_for_server(self, timeout_sec=None):
            return True

        def send_goal_async(self, goal):
            fut = Future()
            label = self.name
            handle = types.SimpleNamespace(accepted=True)
            res_fut = Future()
            handle.get_result_async = lambda: res_fut
            handle.cancel_goal_async = lambda: None

            def finish():
                _time.sleep(0.02)
                status = GoalStatus.STATUS_ABORTED if Bus.fail_label == label else GoalStatus.STATUS_SUCCEEDED
                res_fut.set(types.SimpleNamespace(status=status))
            fut.set(handle)
            threading.Thread(target=finish, daemon=True).start()
            return fut

    class Executor:
        def __init__(self):
            self._stop = threading.Event()

        def add_node(self, n):
            pass

        def spin(self):
            self._stop.wait()

        def shutdown(self):
            self._stop.set()

    state = {"ok": False}
    rclpy = mod("rclpy")
    rclpy.init = lambda args=None: state.update(ok=True)
    rclpy.ok = lambda: state["ok"]
    rclpy.shutdown = lambda: state.update(ok=False)
    rclpy.create_node = lambda name: Node(name)
    mod("rclpy.node").Node = Node
    mod("rclpy.action").ActionClient = ActionClient
    mod("rclpy.executors").SingleThreadedExecutor = Executor
    mod("rclpy.qos").qos_profile_sensor_data = None
    mod("std_msgs")
    mod("std_msgs.msg").String = String
    mod("nav_msgs")
    mod("nav_msgs.msg").Odometry = Odometry
    mod("action_msgs")
    mod("action_msgs.msg").GoalStatus = GoalStatus
    mod("irobot_create_msgs")
    acts = mod("irobot_create_msgs.action")
    acts.DriveDistance = make_action("DriveDistance")
    acts.RotateAngle = make_action("RotateAngle")
    return Bus


try:
    import rclpy as _real_rclpy  # noqa: F401
    _HAVE_REAL_ROS = True
except ImportError:
    _HAVE_REAL_ROS = False


@unittest.skipIf(_HAVE_REAL_ROS, "real rclpy present - fake-ROS handshake test skipped")
class TestRosHandshakeFakeRclpy(unittest.TestCase):
    """Runs the REAL trident_navigator.py node and the REAL Ros2Navigation adapter together
    over fake in-process topics, with the simulated motor/camera. Proves the two programs
    agree on the protocol; does not test real ROS 2 transport."""

    @classmethod
    def setUpClass(cls):
        import sys
        cls.bus = _install_fake_ros()
        import rclpy
        rclpy.init()
        sys.modules.pop("trident_navigator", None)
        import trident_navigator
        cls.tn = trident_navigator

    def make(self, colors, **params):
        import time as _time
        from navigation_interface import Ros2Navigation
        for stop in self.bus.timers:          # silence nodes left over from earlier tests
            stop.set()
        self.bus.timers.clear()
        self.bus.subs.clear()
        self.bus.gen += 1
        self.bus.params = dict(params)
        navnode = self.tn.TridentNavigator()
        cfg = {"request_topic": P.TOPIC_REQUEST, "nav_status_topic": P.TOPIC_NAV_STATUS,
               "unload_status_topic": P.TOPIC_UNLOAD_STATUS, "heartbeat_timeout_s": 3.0,
               "ack_timeout_s": 5.0, "travel_timeout_s": 30.0}
        adapter = Ros2Navigation(cfg, log=lambda *a: None)
        adapter.close = lambda: None          # keep fake rclpy alive between tests
        _time.sleep(0.7)
        rig = Rig(colors)
        rig.seq.nav = adapter
        return rig, navnode, adapter

    def test_full_delivery_over_protocol(self):
        rig, navnode, adapter = self.make(["red", "yellow", "red"])
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["trips"], ["red", "yellow", "red"])
        self.assertTrue(adapter.wait_for_start(adapter._req, timeout=20))
        self.assertEqual(navnode.location, "start")

    def test_stale_and_unauthorised_requests_rejected(self):
        import time as _time
        rig, navnode, adapter = self.make(["red"])
        # Controller has NOT authorised req 1 -> navigator must refuse and not move.
        adapter.announce(P.UNL_IDLE)
        adapter._send(P.goto_msg(1, "red"))
        _time.sleep(0.3)
        self.assertEqual(navnode.phase, P.NAV_IDLE)
        self.assertTrue(adapter._take_event(1, (P.NAV_REJECTED,)))
        # Controller reports the motor active -> refused even with the right id.
        adapter.announce(P.UNL_UNLOADING, next_req=2, destination="red")
        adapter._send(P.goto_msg(2, "red"))
        _time.sleep(0.3)
        self.assertEqual(navnode.phase, P.NAV_IDLE)

    def test_navigation_action_failure_faults_controller(self):
        rig, navnode, adapter = self.make(["yellow"])
        self.bus.fail_label = "/rotate_angle"
        try:
            result = rig.run()
        finally:
            self.bus.fail_label = None
        self.assertEqual(result["status"], "fault")
        self.assertEqual(navnode.phase, P.NAV_FAILED)
        self.assertEqual(rig.last_duty(), rig.neutral)

    def test_three_colours_with_green_on_blue_branch(self):
        rig, navnode, adapter = self.make(["red", "green", "yellow"])          # DEFAULT green route
        self.assertEqual(navnode.green_steps, "blue_branch")
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["trips"], ["red", "green", "yellow"])
        self.assertTrue(adapter.wait_for_start(adapter._req, timeout=20))

    def test_green_custom_route(self):
        rig, navnode, adapter = self.make(["green", "green"], green_route="custom", green_steps="R90,D1.0")
        self.assertEqual(navnode.green_steps, [("R", None), ("D", 1.0)])
        result = rig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["trips"], ["green"])

    def test_green_uses_exact_blue_branch_moves(self):
        rig, navnode, adapter = self.make(["green"])
        moves = []
        navnode.drive = lambda d: moves.append(("drive", d)) or True
        navnode.rotate = lambda a: moves.append(("rotate", a)) or True
        self.assertTrue(navnode.intersection_to_station("green"))
        self.assertTrue(navnode.station_to_intersection("green"))
        green = list(moves)
        moves.clear()
        navnode.intersection_to_station("blue")
        navnode.station_to_intersection("blue")
        self.assertEqual(green, moves)
        L, R, T = math.pi / 2, -math.pi / 2, math.pi
        self.assertEqual(green, [("rotate", L), ("drive", 1.0), ("rotate", R), ("drive", 1.0), ("rotate", T),
                                 ("drive", 1.0), ("rotate", L), ("drive", 1.0), ("rotate", L)])
        self.assertEqual((navnode.drive_speed, navnode.turn_speed), (0.20, 0.45))

    def test_red_and_yellow_routes_unchanged(self):
        rig, navnode, adapter = self.make(["red"])
        moves = []
        navnode.drive = lambda d: moves.append(("drive", d)) or True
        navnode.rotate = lambda a: moves.append(("rotate", a)) or True
        for c in ("red", "yellow"):
            navnode.intersection_to_station(c)
            navnode.station_to_intersection(c)
        L, R, T = math.pi / 2, -math.pi / 2, math.pi
        self.assertEqual(moves, [("drive", 1.0), ("rotate", T), ("drive", 1.0), ("rotate", T),
                                 ("rotate", R), ("drive", 1.0), ("rotate", L), ("drive", 1.0), ("rotate", T),
                                 ("drive", 1.0), ("rotate", R), ("drive", 1.0), ("rotate", R)])

    def test_quick_demo_red_green_yellow_over_protocol(self):
        rig, navnode, adapter = self.make(["red", "green", "yellow"])
        drig = DemoRig(["red", "green", "yellow"])
        drig.seq.nav = adapter
        result = drig.run()
        self.assertEqual(result["status"], "complete", result["message"])
        self.assertEqual(result["trips"], ["red", "green", "yellow"])
        self.assertTrue(adapter.wait_for_start(adapter._req, timeout=20))
        self.assertEqual(navnode.location, "start")

    def test_green_disabled_faults_safely(self):
        rig, navnode, adapter = self.make(["green"], green_route="none")
        self.assertNotIn("green", navnode.stations)
        result = rig.run()
        self.assertEqual(result["status"], "fault")
        self.assertIn("no route configured for the green station", result["message"])
        self.assertEqual(navnode.location, "start")
        self.assertEqual(rig.last_duty(), rig.neutral)


if __name__ == "__main__":
    unittest.main(verbosity=2)
