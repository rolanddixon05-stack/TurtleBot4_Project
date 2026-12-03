#!/usr/bin/env python3
"""
motor_test.py - Direct motor test console (same PCA9685 commands as your manual Python test).

Run:
    python3 motor_test.py            # real motor (channel 12, 50 Hz, neutral 5780 at start)
    python3 motor_test.py --dry-run  # practice: nothing is energised

Commands (type, then Enter):
    f 5600 0.25    forward at duty 5600 for 0.25 s, then neutral
    r 6100 0.25    reverse at duty 6100 for 0.25 s, then neutral
    s              send neutral now
    mode free      linkage DISENGAGED: free spinning to find speeds (no travel tracking)
    mode attached  linkage ATTACHED: your verified forward/reverse time budgets are enforced
    home           confirm the piston is at home (resets the position estimate)
    status         show settings and the position estimate
    ack            clear a latched fault after inspecting the robot
    help           this list
    q              neutral and exit
During a movement, SPACE or s stops it early. Ctrl+C writes neutral and exits.
Duty limits: forward must be below neutral, reverse above, both within max_duty_offset of neutral;
duration > 0 and <= MAX_CONTINUOUS_MOTOR_TIME (3.0 s).
"""

import sys

from motor_controller import KeyWatcher
from quick_demo import (DRY_RUN_STATE_PATH, FORWARD, MAX_CONTINUOUS_MOTOR_TIME, REGIONS, REVERSE,
                        DemoConfig, DemoFault, DemoMotor, DemoState, OperatorStop)


def parse(line):
    """Return (cmd, args) or raise ValueError with a readable message."""
    parts = line.strip().lower().split()
    if not parts:
        return "", []
    cmd = parts[0]
    if cmd in ("f", "r"):
        if len(parts) != 3:
            raise ValueError("use: %s DUTY SECONDS   e.g. %s" % (cmd, "f 5600 0.25" if cmd == "f" else "r 6100 0.25"))
        try:
            duty = int(parts[1])
            seconds = float(parts[2])
        except ValueError:
            raise ValueError("DUTY must be a whole number and SECONDS a number")
        return cmd, [duty, seconds]
    if cmd == "mode":
        if len(parts) != 2 or parts[1] not in ("free", "attached"):
            raise ValueError("use: mode free   or   mode attached")
        return cmd, [parts[1]]
    if cmd in ("s", "q", "home", "status", "ack", "help"):
        return cmd, []
    raise ValueError("unknown command %r (type help)" % cmd)


def _fastest_profile_offset(dcfg, direction):
    n = dcfg.hw["neutral_duty"]
    return max(abs(dcfg.data["profiles"][r]["%s_duty" % direction] - n) for r in REGIONS)


def check_attached(dcfg, state, direction, duty):
    """None if an attached-linkage movement may be enforced with verified limits, else the reason."""
    if dcfg.travel["%s_budget_s" % direction] is None:
        return "%s travel budget is not set (--demo-set %s_budget_s=SECONDS)" % (direction, direction)
    if not state.data.get("position_known"):
        return "piston position unknown - move it home and type: home"
    if abs(duty - dcfg.hw["neutral_duty"]) > _fastest_profile_offset(dcfg, direction):
        return ("duty %d is faster than every saved %s profile duty; the time budget only covers "
                "profile speeds" % (duty, direction))
    return None


def console(dcfg, motor, input_fn=input, out=print, keys_cm=None):
    state = motor.state
    keys_cm = keys_cm or (lambda: KeyWatcher())
    mode = None
    out(__doc__.split("Commands (type, then Enter):")[1].split("Duty limits:")[0])
    out("Saved settings:")
    for line in dcfg.lines():
        out("  " + line)
    out("Choose a mode first: 'mode free' (linkage DISENGAGED) or 'mode attached'.")
    while True:
        try:
            line = input_fn("motor[%s]> " % (mode or "no mode"))
        except EOFError:
            line = "q"
        try:
            cmd, args = parse(line)
        except ValueError as exc:
            out("  " + str(exc))
            continue
        if cmd == "":
            continue
        if cmd == "q":
            motor.neutral()
            out("  " + motor.neutral_text())
            return
        if cmd == "help":
            out(__doc__)
        elif cmd == "s":
            motor.neutral()
            out("  " + motor.neutral_text())
        elif cmd == "status":
            for l in dcfg.lines():
                out("  " + l)
            out("  " + state.estimate_text() + ("" if state.data.get("position_known") else " (POSITION UNKNOWN)"))
            if state.data.get("fault"):
                out("  FAULT: " + state.data["fault"])
        elif cmd == "ack":
            if input_fn("  Inspected the robot? Type ACK: ").strip() == "ACK":
                state.update(fault=None)
                out("  Fault cleared.")
        elif cmd == "home":
            if input_fn("  Is the piston FULLY RETRACTED at home right now? (y/n) ").strip().lower() == "y":
                state.confirm_home()
                out("  Home confirmed; estimate reset.")
        elif cmd == "mode":
            if args[0] == "free":
                if input_fn("  Is the piston linkage DISENGAGED so the axle spins freely? (y/n) ").strip().lower() != "y":
                    out("  Free mode needs the linkage disengaged.")
                    continue
                mode = "free"
                out("  FREE mode: no travel tracking. Re-attach the linkage, move home and type 'home' afterwards.")
            else:
                mode = "attached"
                out("  ATTACHED mode: verified time budgets enforced when set.")
        elif cmd in ("f", "r"):
            if mode is None:
                out("  Choose 'mode free' or 'mode attached' first.")
                continue
            direction = FORWARD if cmd == "f" else REVERSE
            duty, seconds = args
            problem = dcfg.duty_problem(direction, duty) or dcfg.duration_problem(seconds)
            if problem:
                out("  REFUSED: " + problem)
                continue
            enforce = False
            if mode == "attached":
                reason = check_attached(dcfg, state, direction, duty)
                if reason is None:
                    enforce = True
                else:
                    out("  UNPROTECTED: %s. No travel budget can be enforced." % reason)
                    if input_fn("  Watch the crank. Type yes to move anyway: ").strip().lower() != "yes":
                        continue
            try:
                with keys_cm() as keys:
                    _, _, actual = motor.run(direction, target_s=seconds, duty=duty, keys=keys,
                                             enforce_budget=enforce)
                out("  %s duty %d for %.3f s (requested %.3f s). %s" % (direction, duty, actual, seconds,
                                                                      motor.neutral_text()))
            except OperatorStop:
                out("  Stopped early by key. " + motor.neutral_text())
            except DemoFault as exc:
                out("  %s\n  %s" % (exc, motor.neutral_text()))
            if mode == "free" or not enforce:
                state.update(position_known=False)
            out("  " + state.estimate_text())


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    dry = "--dry-run" in argv
    dcfg = DemoConfig()
    state = DemoState(DRY_RUN_STATE_PATH) if dry else DemoState()
    motor = DemoMotor(dcfg, state, dry_run=dry)
    print("Direct motor test%s. MAX_CONTINUOUS_MOTOR_TIME = %.1f s. Keep the motor cutoff in reach." % (
        " (DRY RUN - nothing energised)" if dry else "", MAX_CONTINUOUS_MOTOR_TIME))
    try:
        motor.connect()
        print(motor.neutral_text())
    except Exception as exc:
        print("Motor NOT available: %s\nCheck: source ~/motor_env/bin/activate ; i2cdetect -y 1" % exc)
        return 1
    try:
        console(dcfg, motor)
    except KeyboardInterrupt:
        print("\nCtrl+C")
    finally:
        motor.neutral()
        print(motor.neutral_text())
        motor.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
