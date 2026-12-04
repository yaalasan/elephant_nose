#!/usr/bin/env python3
"""
jog_teach.py -- interactive pose teaching for the continuum arm.

These servos are not back-drivable by hand, so poses are taught by nudging
the arm in small software steps ("jogging") and saving the result.

Usage:
    python3 jog_teach.py --port /dev/ttyUSB0    # real hardware
    python3 jog_teach.py --sim                  # simulator, no hardware

Keys (case-sensitive):
    i / k    upper segment: bend forward / backward   (fb axis)
    j / l    upper segment: bend left / right         (lr axis)
    I / K    lower segment: bend forward / backward
    J / L    lower segment: bend left / right
    +/-      bigger / smaller jog step
    0        home (arm straight)
    s        save current pose (asks for a name) -> poses.json
    p        replay a saved pose
    q        quit

Every keypress moves the arm by one jog step. The pairing rules, coupling
compensation and safety limits from the Arm class all apply automatically.
With fewer than 8 servos connected the extra sync slots are simply ignored
by the bus, so partial rigs can be jogged too.
"""

import argparse
import json
import math
import sys

from tdcr_arm import Arm, ArmConfig, SimBackend

POSES_FILE = "poses.json"


# ---------------------------------------------------------------------
# single-keypress input, cross-platform (Windows: msvcrt, POSIX: termios)
# ---------------------------------------------------------------------
def make_getch():
    if not sys.stdin.isatty():
        # piped input (scripts, smoke tests): plain reads, no raw mode
        return lambda: sys.stdin.read(1)
    try:
        import msvcrt
        return lambda: msvcrt.getwch()
    except ImportError:
        import termios, tty
        def getch():
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            try:
                tty.setraw(fd)
                return sys.stdin.read(1)
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return getch


def describe(state):
    """Human-readable summary of the arm state."""
    parts = []
    for seg in ("upper", "lower"):
        fb, lr = state[seg]["fb"], state[seg]["lr"]
        amount = math.hypot(fb, lr)
        direction = math.degrees(math.atan2(lr, fb)) % 360 if amount > 1e-9 else 0.0
        parts.append(f"{seg}: {amount:5.1f} deg @ {direction:5.1f} deg  (fb={fb:+6.1f}, lr={lr:+6.1f})")
    return " | ".join(parts)


def main():
    ap = argparse.ArgumentParser(description="interactive jog-teaching for the arm")
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--sim", action="store_true", help="run against the simulator")
    args = ap.parse_args()

    if args.sim or not args.port:
        backend = SimBackend(ArmConfig().all_servo_ids)
        print("[simulator mode]" if args.sim else "[no --port given, simulator mode]")
    else:
        from tdcr_arm import RealBackend
        backend = RealBackend(args.port)
        print(f"[hardware on {args.port}]")

    arm = Arm(backend, ArmConfig())
    getch = make_getch()
    step = 2.0          # jog step, degrees of segment bend
    jog_ms = 400        # servo travel time per step

    print(f"\nstep = {step} deg | jog time = {jog_ms} ms | keys: i/k j/l upper, "
          f"I/K J/L lower, +/- step, 0 home, s save, p replay, q quit\n")
    arm.home(duration_ms=2000)

    try:
        while True:
            key = getch()
            seg = None
            if key in "ikjlIKJL":
                seg = "upper" if key.islower() else "lower"
                axis = "fb" if key.lower() in "ik" else "lr"
                sign = 1 if key.lower() in "il" else -1
                arm.state[seg][axis] += sign * step
            elif key == "+":
                step = min(step * 2, 16.0)
            elif key == "-":
                step = max(step / 2, 0.5)
            elif key == "0":
                arm.state = {"upper": {"fb": 0.0, "lr": 0.0},
                             "lower": {"fb": 0.0, "lr": 0.0}}
            elif key == "s":
                term_restore_and_prompt(arm)
                continue
            elif key == "p":
                replay_prompt(arm, getch)
                continue
            elif key == "q":
                print("\nhoming and quitting ...")
                arm.home(duration_ms=2000)
                break
            else:
                continue

            try:
                arm._apply(duration_ms=jog_ms)
            except Exception as e:
                print(f"\nrejected by safety layer: {e}")
                # undo the failed step
                arm.state[seg][axis] -= sign * step
                continue
            print(describe(arm.state) + f"   [step {step} deg]")
    finally:
        backend.close()


def term_restore_and_prompt(arm):
    """Save the current pose under a name."""
    name = input("\npose name (then Enter): ").strip()
    if not name:
        print("empty name, pose not saved")
        print(describe(arm.state))
        return
    poses = load_poses()
    poses[name] = {"state": {seg: dict(ax) for seg, ax in arm.state.items()},
                   "servo_targets": arm.compute_targets()}
    with open(POSES_FILE, "w") as f:
        json.dump(poses, f, indent=2)
    print(f"saved '{name}' -> {POSES_FILE}")
    print(describe(arm.state))


def replay_prompt(arm, getch):
    poses = load_poses()
    if not poses:
        print("\nno saved poses yet"); return
    names = list(poses)
    print("\nsaved poses:")
    for n, name in enumerate(names):
        print(f"  {n}: {name}")
    choice = input("name or number to replay (then Enter): ").strip()
    pose = poses.get(choice)                      # try as name first
    if pose is None and choice.isdigit() and int(choice) < len(names):
        pose = poses[names[int(choice)]]          # then as number
    if pose is None:
        print("invalid choice"); return
    arm.state = {seg: dict(ax) for seg, ax in pose["state"].items()}
    arm._apply(duration_ms=2000)
    print("replaying:", describe(arm.state))


def load_poses():
    try:
        with open(POSES_FILE) as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return {}


if __name__ == "__main__":
    main()