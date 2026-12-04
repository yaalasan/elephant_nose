"""
Servo bus backends.

Two interchangeable backends speak the same small interface, so ALL arm logic
can be developed and tested without hardware:

  RealBackend -- talks to the physical bus through the official FashionStar
                 Python SDK (fashionstar-uart-sdk) over a UC-01 USB adapter.
  SimBackend  -- simulates 8 HA8-U25-M servos in software: trapezoid-ish
                 motion over time, angle readback, plausible feedback values.

Interface (duck-typed):
  ping(servo_id) -> bool
  sync_move_mturn(targets: dict[int, float], duration_ms: int,
                  t_acc_ms: int, t_dec_ms: int, power_mw: int) -> None
      ^ the important one: ALL servos receive their targets and start at the
        same instant (on real hardware this is the 0x19 sync command).
  get_angle(servo_id) -> float          (multi-turn angle, degrees)
  get_feedback(servo_id) -> dict        (voltage_v, current_ma, temp_c, power_mw)
  stop_all()                            (decelerating emergency stop)
  set_damping(servo_id, power_mw)       (teach-by-hand mode)
  close()
"""

import math
import threading
import time


# ----------------------------------------------------------------------
# Real hardware backend
# ----------------------------------------------------------------------
class RealBackend:
    """Physical bus via the official FashionStar SDK + a UC-01 TTL/USB board."""

    def __init__(self, port: str, baudrate: int = 115200):
        import serial  # pyserial, only needed on the real machine
        import fashionstar_uart_sdk as uservo

        self._uservo_mod = uservo
        self.uart = self._open_serial(port, baudrate)
        self.mgr = uservo.UartServoManager(self.uart)

    @staticmethod
    def _open_serial(port, baudrate):
        import serial
        return serial.Serial(port=port, baudrate=baudrate,
                             parity=serial.PARITY_NONE, stopbits=1,
                             bytesize=8, timeout=0)

    # -- discovery -----------------------------------------------------
    def scan(self, max_id: int = 20):
        """Ping IDs 0..max_id, return the set of IDs that answered."""
        return set(self.mgr.scan_servo(max_id))

    def ping(self, servo_id: int) -> bool:
        return bool(self.mgr.ping(servo_id))

    # ------------------------------------------------------------------
    def sync_move_mturn(self, targets, duration_ms, t_acc_ms, t_dec_ms, power_mw):
        """One broadcast sync command (0x19): every servo starts together.

        Each per-servo blob is the body of a multi-turn-by-interval command:
        <BiIHHH = id, angle(0.1 deg), interval(ms), t_acc, t_dec, power(mW)
        (15 bytes, matching the SDK's sync data layout).
        """
        import struct
        uservo = self._uservo_mod
        blobs = []
        for sid, deg in targets.items():
            angle01 = max(-3686400, min(3686400, int(round(deg * 10))))
            blobs.append(struct.pack("<BiIHHH", sid, angle01, int(duration_ms),
                                     int(t_acc_ms), int(t_dec_ms), int(power_mw)))
        self.mgr.send_sync_multiturnanglebyinterval(
            uservo.UartServoManager.CODE_SET_SERVO_ANGLE_MTURN_BY_INTERVAL,
            len(blobs), blobs)
        # keep the SDK's internal shadow state roughly in sync
        for sid, deg in targets.items():
            if sid in self.mgr.servos:
                self.mgr.servos[sid].move(deg)

    # -- single-servo helpers (setup, damping, calibration) ------------
    def set_angle_mturn(self, servo_id, deg, duration_ms=0, power_mw=0):
        self.mgr.set_servo_angle(servo_id, deg, is_mturn=True,
                                 interval=duration_ms, power=power_mw)

    def get_angle(self, servo_id, retries=3) -> float:
        for _ in range(retries):
            val = self.mgr.query_servo_mturn_angle(servo_id, realtime=True)
            if val is not None:
                return float(val)
        time.sleep(0.02)
        raise ConnectionError(
            f"servo {servo_id}: no response to angle query "
            f"(check it is connected, powered, and has this bus ID)")

    def _query_checked(self, func, servo_id, what, retries=3):
        for _ in range(retries):
            val = func(servo_id, realtime=True)
            if val is not None:
                return float(val)
            time.sleep(0.02)
        raise ConnectionError(
            f"servo {servo_id}: no response to {what} query "
            f"(check it is connected, powered, and has this bus ID)")

    def get_feedback(self, servo_id) -> dict:
        return {
            "voltage_v": self._query_checked(self.mgr.query_voltage, servo_id, "voltage"),
            "current_ma": self._query_checked(self.mgr.query_current, servo_id, "current"),
            "temp_c": self._query_checked(self.mgr.query_temperature, servo_id, "temperature"),
            "power_mw": self._query_checked(self.mgr.query_power, servo_id, "power"),
        }

    def set_damping(self, servo_id, power_mw=500):
        self.mgr.set_damping(servo_id, power_mw)

    def stop_all(self, servo_ids):
        # method 0x11 = stop and HOLD torque (positions freeze; the arm stays
        # tensioned). 0x10 would release torque and drop all wire tension at
        # once -- violent on a tensioned arm. 0x12 = enter damping mode.
        for sid in servo_ids:
            self.mgr.stop_on_control_mode(sid, method=0x11, power=500)

    def set_origin(self, servo_id):
        self.mgr.set_origin_point(servo_id)

    def reset_mturn_angle(self, servo_id):
        self.mgr.reset_multi_turn_angle(servo_id)

    def close(self):
        try:
            self.uart.close()
        except Exception:
            pass


# ----------------------------------------------------------------------
# Simulator backend
# ----------------------------------------------------------------------
class _SimServo:
    """One simulated bus servo: moves toward a target over a set duration."""

    def __init__(self, sid):
        self.id = sid
        self.angle = 90.0           # degrees, multi-turn
        self._start = 90.0
        self._target = 90.0
        self._t0 = time.monotonic()
        self._duration = 0.0
        self.online = True
        self.voltage_v = 7.4
        self.temp_c = 35.0

    def move_to(self, deg, duration_ms):
        self._start = self.angle
        self._target = deg
        self._t0 = time.monotonic()
        self._duration = max(duration_ms, 1) / 1000.0

    def update(self):
        if self._duration <= 0:
            self.angle = self._target
            return
        f = min((time.monotonic() - self._t0) / self._duration, 1.0)
        # smoothstep easing ~ trapezoidal profile
        f = f * f * (3 - 2 * f)
        self.angle = self._start + (self._target - self._start) * f

    @property
    def moving(self):
        return self.angle != self._target

    @property
    def current_ma(self):
        # crude load model: current proportional to remaining travel + base
        remaining = abs(self._target - self.angle)
        return 80.0 + min(remaining * 4.0, 1200.0)


class SimBackend:
    """Simulates the 8-servo bus. No serial port, no hardware, no SDK."""

    def __init__(self, servo_ids, time_scale: float = 1.0):
        self.servos = {sid: _SimServo(sid) for sid in servo_ids}
        self.time_scale = time_scale
        self._lock = threading.Lock()
        self.sync_log = []   # records every sync command: (timestamp, targets, duration)

    def ping(self, servo_id) -> bool:
        return servo_id in self.servos and self.servos[servo_id].online

    def scan(self, max_id=20):
        return {sid for sid in self.servos if sid <= max_id}

    def sync_move_mturn(self, targets, duration_ms, t_acc_ms, t_dec_ms, power_mw):
        with self._lock:
            started = time.monotonic()
            for sid, deg in targets.items():
                self.servos[sid].move_to(deg, duration_ms * self.time_scale)
            self.sync_log.append((started, dict(targets), duration_ms))

    def set_angle_mturn(self, servo_id, deg, duration_ms=0, power_mw=0):
        with self._lock:
            self.servos[servo_id].move_to(deg, duration_ms * self.time_scale)

    def get_angle(self, servo_id) -> float:
        with self._lock:
            s = self.servos[servo_id]
            s.update()
            return s.angle

    def get_feedback(self, servo_id) -> dict:
        with self._lock:
            s = self.servos[servo_id]
            s.update()
            return {"voltage_v": s.voltage_v, "current_ma": s.current_ma,
                    "temp_c": s.temp_c, "power_mw": s.current_ma * s.voltage_v}

    def set_damping(self, servo_id, power_mw=500):
        pass  # nothing to simulate

    def stop_all(self, servo_ids):
        with self._lock:
            for sid in servo_ids:
                s = self.servos[sid]
                s.update()
                s.move_to(s.angle, 300)  # quick decelerating stop

    def wait_until_idle(self, timeout=30.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self._lock:
                for s in self.servos.values():
                    s.update()
                if not any(s.moving for s in self.servos.values()):
                    return True
            time.sleep(0.01)
        return False

    def close(self):
        pass
