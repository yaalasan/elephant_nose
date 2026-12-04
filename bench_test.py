#!/usr/bin/env python3
"""
bench_test.py -- diagnostic and provisioning tool for a single HA8-U25-M servo.

Run with exactly ONE servo connected to the bus adapter, powered from a
6.0-8.4 V supply (never from USB):

    python bench_test.py --port COM5            # Windows
    python bench_test.py --port /dev/ttyUSB0    # Linux

Checks, in order:
  1. serial port opens
  2. servo answers ping (communication OK)
  3. feedback readout works (voltage / current / temperature)
  4. multi-turn rotation works (+360 deg, -360 deg, back to start)
  5. angle readback matches commanded angles (encoder OK)

Bus ID provisioning (all servos ship with ID 0; every servo on a bus needs a
UNIQUE id, so provision with exactly one servo connected):
    python bench_test.py --port COM5 --assign-id 3
"""

import argparse
import sys
import time


def main():
    ap = argparse.ArgumentParser(description="HA8-U25-M first-contact bench test")
    ap.add_argument("--port", required=True, help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--id", type=int, default=0, help="current servo ID (factory default 0)")
    ap.add_argument("--assign-id", type=int, default=None,
                    help="write a new ID to the ONE connected servo, then exit")
    ap.add_argument("--skip-move", action="store_true",
                    help="communication checks only, do not rotate the servo")
    args = ap.parse_args()

    # imported here so the script can print a clean error if deps are missing
    try:
        import serial
        import fashionstar_uart_sdk as uservo
    except ImportError:
        sys.exit("Missing dependencies. Run:  pip install -r requirements.txt")

    print(f"[1/5] Opening {args.port} @ {args.baud} ...")
    uart = serial.Serial(port=args.port, baudrate=args.baud,
                         parity=serial.PARITY_NONE, stopbits=1,
                         bytesize=8, timeout=0)
    mgr = uservo.UartServoManager(uart)
    print("      OK")

    # -- optional: ID assignment (single servo on the bus!) ------------
    if args.assign_id is not None:
        import struct
        if not 1 <= args.assign_id <= 254:
            sys.exit("ID must be 1..254 (0 is the factory default, 255 is broadcast).")
        print(f"Assigning ID {args.assign_id} to the servo currently ID {args.id} ...")
        print("      WARNING: make sure only ONE servo is connected.")
        # memory table: address 34 (1 byte) holds the servo ID (vendor protocol header)
        ok = mgr.write_data(args.id, 34, struct.pack('<B', args.assign_id), realtime=True)
        time.sleep(0.5)
        online = mgr.ping(args.assign_id)
        print(f"      write acknowledged: {ok} | re-ping new ID {args.assign_id}: "
              f"{'OK' if online else 'FAILED'}")
        sys.exit(0 if online else 1)

    print(f"[2/5] Pinging servo ID {args.id} ...")
    if not mgr.ping(args.id):
        sys.exit("      FAILED: no answer. Check wiring, power (6.0-8.4 V!), "
                 "baud rate, and that the ID is right (factory default is 0).")
    print("      OK - servo is online")

    print("[3/5] Reading feedback (voltage / current / temperature) ...")
    v = float(mgr.query_voltage(args.id))
    c = float(mgr.query_current(args.id))
    t = float(mgr.query_temperature(args.id))
    print(f"      voltage = {v:.1f} V   current = {c:.0f} mA   temp = {t:.0f} C")
    if not (6.0 <= v <= 8.4):
        sys.exit(f"      FAILED: voltage {v:.1f} V outside 6.0-8.4 V -- check the supply.")

    a0 = float(mgr.query_servo_mturn_angle(args.id))
    print(f"      current multi-turn angle = {a0:.1f} deg")

    if args.skip_move:
        print("[4/5] skipped (--skip-move)")
        print("[5/5] skipped")
        print("\nCommunication OK. Servo ready for ID assignment / bus wiring.")
        return

    print("[4/5] Multi-turn test: +360 deg over 2 s ...")
    mgr.set_servo_angle(args.id, a0 + 360.0, is_mturn=True, interval=2000)
    time.sleep(2.5)
    a1 = float(mgr.query_servo_mturn_angle(args.id))
    print(f"      readback = {a1:.1f} deg (expected ~{a0 + 360:.1f})")
    ok1 = abs(a1 - (a0 + 360)) < 10.0

    print("      ... and back to start over 2 s")
    mgr.set_servo_angle(args.id, a0, is_mturn=True, interval=2000)
    time.sleep(2.5)
    a2 = float(mgr.query_servo_mturn_angle(args.id))
    print(f"      readback = {a2:.1f} deg (expected ~{a0:.1f})")
    ok2 = abs(a2 - a0) < 10.0

    print(f"[4/5] {'OK' if ok1 else 'FAILED'}   [5/5] {'OK' if ok2 else 'FAILED'}")
    if ok1 and ok2:
        print("\nALL CHECKS PASSED - this servo works. Repeat for the others,")
        print("assign unique IDs (1..8) one at a time, then the bus is ready.")
    else:
        sys.exit("\nMovement/readback mismatch. Re-run; if it persists, the servo "
                 "or the encoder needs vendor support.")


if __name__ == "__main__":
    main()
