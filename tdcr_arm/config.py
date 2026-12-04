"""
Configuration for the 8-tendon continuum robotic arm.

Everything that changes from lab to lab (servo IDs, which wire goes where,
spool size, calibration constants) lives here and ONLY here.
"""

from dataclasses import dataclass, field


@dataclass
class ArmConfig:
    # ------------------------------------------------------------------
    # Wiring map. Convention:
    #   upper segment = 4 servos driving the whole arm
    #   lower segment = 4 servos driving only the bottom half
    # Each segment has two antagonistic pairs:
    #   fb = forward/backward pair, lr = left/right pair.
    # Pair rule: the two servos of a pair always move oppositely around
    # `neutral_deg`, i.e. angle(A) + angle(B) == 2 * neutral_deg at all times.
    # ------------------------------------------------------------------
    # Servo bus IDs (assigned with bench_test.py --assign-id).
    # Convention: IDs 1..4 = upper segment, 5..8 = lower segment.
    upper_fb: tuple = (1, 2)   # (wire that pulls forward, wire that pulls backward)
    upper_lr: tuple = (3, 4)
    lower_fb: tuple = (5, 6)
    lower_lr: tuple = (7, 8)

    neutral_deg: float = 90.0      # servo angle at which all wires are just taut
    neutral_offsets: dict = field(default_factory=dict)  # per-ID zero calibration, filled in the lab

    # ------------------------------------------------------------------
    # Kinematics / calibration constants (calibrated on the physical arm,
    # see the "Hardware commissioning" section of the README).
    # ------------------------------------------------------------------
    # How many degrees of spool rotation correspond to 1 degree of arm bend.
    # The default 1.0 is a placeholder and MUST be calibrated.
    upper_gain: float = 1.0        # servo-deg per arm-bend-deg, upper segment
    lower_gain: float = 1.0        # servo-deg per arm-bend-deg, lower segment

    # Inter-segment coupling compensation. When the lower segment bends by
    # theta, the upper tendons are parasitically tightened; the controller
    # feeds them kappa * theta of corrective travel. 0.0 = compensation off.
    kappa: float = 0.0

    # Spool radius, for converting rotation <-> tendon pull length (mm).
    spool_radius_mm: float = 6.0   # placeholder -- measure the real spools

    # ------------------------------------------------------------------
    # Safety limits (software-enforced, checked before EVERY command).
    # ------------------------------------------------------------------
    max_bend_deg: float = 60.0         # max bend of one segment from straight
    max_servo_travel_deg: float = 720.0  # max |angle - neutral| per servo (multi-turn!)
    max_current_ma: float = 2500.0     # warn/stop threshold per servo (rated ~3.4 kg*cm)
    max_temp_c: float = 70.0
    min_voltage_v: float = 6.0
    max_voltage_v: float = 8.4

    # Motion defaults
    default_duration_ms: int = 2000    # default time for a full pose change
    t_acc_ms: int = 100                # trapezoidal accel time (servo-side)
    t_dec_ms: int = 100
    power_limit_mw: int = 0            # 0 = no explicit power cap

    @property
    def all_servo_ids(self):
        return list(self.upper_fb + self.upper_lr + self.lower_fb + self.lower_lr)

    def pairs(self, segment: str):
        """Return ((fb_A, fb_B), (lr_A, lr_B)) for 'upper' or 'lower'."""
        if segment == "upper":
            return self.upper_fb, self.upper_lr
        if segment == "lower":
            return self.lower_fb, self.lower_lr
        raise ValueError(f"unknown segment {segment!r}, expected 'upper' or 'lower'")
