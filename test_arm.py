#!/usr/bin/env python3
"""
test_arm.py -- invariant tests, runnable with NO hardware (uses SimBackend).

    python test_arm.py

These tests encode the lab's rules as executable checks. If any future code
change breaks pairing, synchronization, compensation or safety, a test here
turns red before the arm ever moves.
"""

import math

from tdcr_arm import Arm, ArmConfig, SimBackend, SafetyError

NEUTRAL = 90.0
PAIRS = [(1, 2), (3, 4), (5, 6), (7, 8)]


def make_arm(**cfg_kw):
    cfg = ArmConfig(**cfg_kw)
    return Arm(SimBackend(cfg.all_servo_ids), cfg), cfg


def check(name, cond):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}")
    if not cond:
        raise AssertionError(name)


def test_pair_invariant():
    arm, _ = make_arm()
    for segment, direction, amount in [("upper", 0, 40), ("upper", 37, 55),
                                       ("lower", 90, 30), ("lower", 210, 60)]:
        targets = arm.bend(segment, direction, amount)
        for a, b in PAIRS:
            check(f"pair ({a},{b}) sums to 2*neutral after bend({segment},{direction},{amount})",
                  abs(targets[a] + targets[b] - 2 * NEUTRAL) < 1e-9)


def test_s_shape_opposite():
    arm, _ = make_arm()
    arm.s_shape(upper_amount=35, lower_amount=35, direction_deg=0)
    check("S shape: upper and lower deflections are opposite",
          math.copysign(1, arm.state["upper"]["fb"]) != math.copysign(1, arm.state["lower"]["fb"]))


def test_kappa_compensation():
    arm, cfg = make_arm(kappa=0.5)
    arm.home()
    targets = arm.bend("lower", direction_deg=0, amount_deg=30)
    # upper fb pair must feed kappa * 30 * gain extra even though upper bend = 0
    extra = targets[1] - NEUTRAL
    check("upper wire feeds kappa*theta_lower extra when only the lower bends",
          abs(extra - cfg.upper_gain * 0.5 * 30) < 1e-9)
    # and the pair invariant still holds under compensation
    check("pair (1,2) invariant holds with compensation on",
          abs(targets[1] + targets[2] - 2 * NEUTRAL) < 1e-9)


def test_safety_limits():
    arm, _ = make_arm(max_bend_deg=60)
    try:
        arm.bend("upper", 0, 90)
        check("over-limit bend is rejected", False)
    except SafetyError:
        check("over-limit bend is rejected", True)
    try:
        arm.bend("upper", 0, -5)
        check("negative bend is rejected", False)
    except SafetyError:
        check("negative bend is rejected", True)


def test_travel_limit():
    arm, _ = make_arm(upper_gain=100.0, max_bend_deg=60, max_servo_travel_deg=720)
    try:
        arm.bend("upper", 0, 60)   # 60 deg * gain 100 = 6000 deg >> 720 travel
        check("servo travel limit is enforced", False)
    except SafetyError:
        check("servo travel limit is enforced", True)


def test_sync_and_arrival():
    arm, _ = make_arm()
    arm.home(duration_ms=500)
    arm.bend("upper", 45, 30, duration_ms=800)
    arm.backend.wait_until_idle()
    log = arm.backend.sync_log
    check("one broadcast sync command carries all 8 targets",
          len(log) >= 1 and all(len(t) == 8 for _, t, _ in log))
    started, targets, duration = log[-1]
    angles = arm.get_angles()
    check("all servos arrived at their targets",
          all(abs(angles[sid] - deg) < 1e-6 for sid, deg in targets.items()))


if __name__ == "__main__":
    print("test_pair_invariant");        test_pair_invariant()
    print("test_s_shape_opposite");      test_s_shape_opposite()
    print("test_kappa_compensation");    test_kappa_compensation()
    print("test_safety_limits");         test_safety_limits()
    print("test_travel_limit");          test_travel_limit()
    print("test_sync_and_arrival");      test_sync_and_arrival()
    print("\nALL TESTS PASSED")
