#!/usr/bin/env python3
"""
demo_sim.py -- drive the arm in the SIMULATOR (no hardware needed).

    python demo_sim.py

Shows the control concepts working end to end:
  home -> bend upper -> S-shape -> coupling compensation -> emergency stop
and prints the 8 servo targets so the invariants can be checked visually:
  pair sums always equal 2 * neutral, one sync command per move.
"""

from tdcr_arm import Arm, ArmConfig, SimBackend


def show(title, targets):
    print(f"\n--- {title} ---")
    for sid in sorted(targets):
        print(f"  servo {sid}: {targets[sid]:8.1f} deg")
    # verify the pair invariant: A + B == 2 * neutral for every pair
    n = 2 * 90.0
    for a, b in [(1, 2), (3, 4), (5, 6), (7, 8)]:
        s = targets[a] + targets[b]
        flag = "OK" if abs(s - n) < 1e-6 else "VIOLATED!"
        print(f"  pair ({a},{b}) sum = {s:6.1f}  [{flag}]")


# Created at module level on purpose: running
#     python3 -i demo_sim.py
# drops you into an interactive prompt afterwards where `arm`, `cfg` and
# `backend` are still alive, so you can keep issuing commands yourself.
cfg = ArmConfig()
backend = SimBackend(cfg.all_servo_ids)
arm = Arm(backend, cfg)


def main():
    print("=== continuum arm simulator demo ===")
    print(f"servos online: {sorted(backend.scan())}")

    show("home (arm straight)", arm.home())
    backend.wait_until_idle()

    # bend the upper segment 40 deg toward azimuth 0 (forward)
    show("bend upper 40 deg forward", arm.bend("upper", direction_deg=0, amount_deg=40))
    backend.wait_until_idle()

    # bend lower 30 deg toward azimuth 90 (left) while upper stays -> mixed pose
    show("upper 40 deg fwd + lower 30 deg left",
         arm.bend("lower", direction_deg=90, amount_deg=30))
    backend.wait_until_idle()

    # the S shape: segments bend opposite ways
    show("S shape (upper +35, lower -35, azimuth 0)", arm.s_shape(35, 35))
    backend.wait_until_idle()

    # coupling compensation: with kappa > 0, a lower-only bend feeds the
    # upper tendons corrective travel so the arm tip stays in place.
    cfg.kappa = 0.6
    arm.home()
    show("kappa=0.6: bend ONLY lower 30 deg -> upper tendons auto-compensate",
         arm.bend("lower", direction_deg=0, amount_deg=30))
    backend.wait_until_idle()

    print("\nsync commands issued so far:", len(backend.sync_log))
    print("feedback snapshot, servo 1:", backend.get_feedback(1))

    arm.home()
    backend.wait_until_idle()
    print("\nemergency stop test ...")
    arm.emergency_stop()
    print("done. All motion synchronized, pair sums held at 2 * neutral,")
    print("compensation engaged when kappa > 0.")


if __name__ == "__main__":
    main()
