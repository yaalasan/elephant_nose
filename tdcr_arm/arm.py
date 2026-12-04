"""
Arm-level control API.

Callers command the arm ("bend upper segment 45 deg toward 30 deg azimuth",
"make an S", "go straight"); this layer computes the 8 servo targets and
enforces the control invariants in software:

  Rule 1 (antagonistic pairs):  angle(A) + angle(B) == 2 * neutral, always.
  Rule 2 (simultaneity):       every servo in a move starts and ends together
                               (one broadcast sync command, same duration).
  Rule 3 (coupling comp.):     a lower-segment bend parasitically tightens the
                               upper tendons; they are fed kappa * theta_lower
                               of corrective travel to compensate.
  Rule 4 (safety):             every target is range-checked before anything
                               is sent to the bus.

Geometry: a bend of `amount` degrees in azimuth `direction_deg` decomposes
onto the two orthogonal pairs:
    fb_deflection = amount * cos(direction)   (forward/backward pair)
    lr_deflection = amount * sin(direction)   (left/right pair)
A positive pair deflection means servo A winds in (pulls) by gain * d and
servo B unwinds by the same amount -- the sum stays 2 * neutral.
"""

import math
import time

from .config import ArmConfig


class SafetyError(RuntimeError):
    """Raised when a commanded motion would exceed a configured limit."""


class Arm:
    def __init__(self, backend, config: ArmConfig = None):
        self.cfg = config or ArmConfig()
        self.backend = backend
        # logical state of the arm, in arm coordinates
        self.state = {
            "upper": {"fb": 0.0, "lr": 0.0},   # segment deflections, degrees
            "lower": {"fb": 0.0, "lr": 0.0},
        }

    # ------------------------------------------------------------------
    # wire math
    # ------------------------------------------------------------------
    def _gain(self, segment):
        return self.cfg.upper_gain if segment == "upper" else self.cfg.lower_gain

    def compute_targets(self):
        """Current arm state -> dict {servo_id: target_deg}. Pure function."""
        cfg = self.cfg
        n = cfg.neutral_deg
        targets = {}

        up = self.state["upper"]
        lo = self.state["lower"]

        # Rule 3: lower bend tightens the upper tendons -> compensate.
        # The compensation keeps the pair invariant intact (A gets +d, B gets -d).
        up_fb_eff = up["fb"] + cfg.kappa * lo["fb"]
        up_lr_eff = up["lr"] + cfg.kappa * lo["lr"]

        for segment, fb_eff, lr_eff in (("upper", up_fb_eff, up_lr_eff),
                                        ("lower", lo["fb"], lo["lr"])):
            g = self._gain(segment)
            (fb_a, fb_b), (lr_a, lr_b) = cfg.pairs(segment)
            targets[fb_a] = n + g * fb_eff
            targets[fb_b] = n - g * fb_eff
            targets[lr_a] = n + g * lr_eff
            targets[lr_b] = n - g * lr_eff

        # per-servo zero calibration offsets
        for sid, off in cfg.neutral_offsets.items():
            if sid in targets:
                targets[sid] += off
        return targets

    # ------------------------------------------------------------------
    # safety
    # ------------------------------------------------------------------
    def _check_targets(self, targets):
        cfg = self.cfg
        for sid, deg in targets.items():
            off = cfg.neutral_offsets.get(sid, 0.0)
            if abs(deg - cfg.neutral_deg - off) > cfg.max_servo_travel_deg:
                raise SafetyError(
                    f"servo {sid} target {deg:.1f} deg exceeds travel limit "
                    f"+/-{cfg.max_servo_travel_deg} deg around neutral")
        for seg in ("upper", "lower"):
            mag = math.hypot(self.state[seg]["fb"], self.state[seg]["lr"])
            if mag > cfg.max_bend_deg + 1e-9:
                raise SafetyError(
                    f"{seg} segment bend {mag:.1f} deg exceeds limit "
                    f"{cfg.max_bend_deg} deg")

    def check_feedback(self):
        """Read voltage/current/temp of every servo; return list of warnings."""
        warnings = []
        cfg = self.cfg
        for sid in cfg.all_servo_ids:
            fb = self.backend.get_feedback(sid)
            if fb["current_ma"] > cfg.max_current_ma:
                warnings.append(f"servo {sid}: current {fb['current_ma']:.0f} mA "
                                f"> limit {cfg.max_current_ma:.0f} mA (wire over-tension?)")
            if fb["temp_c"] > cfg.max_temp_c:
                warnings.append(f"servo {sid}: temperature {fb['temp_c']:.0f} C "
                                f"> limit {cfg.max_temp_c:.0f} C")
            if not (cfg.min_voltage_v <= fb["voltage_v"] <= cfg.max_voltage_v):
                warnings.append(f"servo {sid}: voltage {fb['voltage_v']:.1f} V "
                                f"outside [{cfg.min_voltage_v}, {cfg.max_voltage_v}] V")
        return warnings

    # ------------------------------------------------------------------
    # motion primitives (what users call)
    # ------------------------------------------------------------------
    def _apply(self, duration_ms=None):
        """Validate current state's targets and fire ONE sync command."""
        duration_ms = duration_ms or self.cfg.default_duration_ms
        targets = self.compute_targets()
        self._check_targets(targets)
        self.backend.sync_move_mturn(targets, duration_ms,
                                     self.cfg.t_acc_ms, self.cfg.t_dec_ms,
                                     self.cfg.power_limit_mw)
        return targets

    def bend(self, segment: str, direction_deg: float, amount_deg: float,
             duration_ms: int = None):
        """Bend one segment by `amount_deg` toward azimuth `direction_deg`.

        direction: 0 = forward, 90 = left, 180 = backward, 270 = right
        (adjust the pair assignment in config.py to match the physical wiring).
        """
        if not (0.0 <= amount_deg <= self.cfg.max_bend_deg):
            raise SafetyError(f"bend amount {amount_deg} exceeds limit "
                              f"{self.cfg.max_bend_deg} deg")
        self.cfg.pairs(segment)  # validates the segment name
        self.state[segment]["fb"] = amount_deg * math.cos(math.radians(direction_deg))
        self.state[segment]["lr"] = amount_deg * math.sin(math.radians(direction_deg))
        return self._apply(duration_ms)

    def s_shape(self, upper_amount: float, lower_amount: float,
                direction_deg: float = 0.0, duration_ms: int = None):
        """The S: segments bend OPPOSITE ways in the same azimuth plane."""
        self.state["lower"]["fb"] = lower_amount * math.cos(math.radians(direction_deg))
        self.state["lower"]["lr"] = lower_amount * math.sin(math.radians(direction_deg))
        # opposite direction for the upper segment
        self.state["upper"]["fb"] = upper_amount * math.cos(math.radians(direction_deg + 180))
        self.state["upper"]["lr"] = upper_amount * math.sin(math.radians(direction_deg + 180))
        return self._apply(duration_ms)

    def home(self, duration_ms: int = None):
        """All wires back to neutral (arm straight)."""
        self.state = {"upper": {"fb": 0.0, "lr": 0.0},
                      "lower": {"fb": 0.0, "lr": 0.0}}
        return self._apply(duration_ms)

    # ------------------------------------------------------------------
    # status & emergency
    # ------------------------------------------------------------------
    def get_angles(self):
        return {sid: self.backend.get_angle(sid) for sid in self.cfg.all_servo_ids}

    def emergency_stop(self):
        """Decelerating stop of all 8 servos (never cut tensioned wires dead)."""
        self.backend.stop_all(self.cfg.all_servo_ids)

    def wait(self):
        """Block until the backend reports the move finished (sim only; on real
        hardware just sleep the commanded duration)."""
        if hasattr(self.backend, "wait_until_idle"):
            self.backend.wait_until_idle()
        else:
            time.sleep(self.cfg.default_duration_ms / 1000.0)
