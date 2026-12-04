# Continuum Arm Control

Control software for an 8-tendon, two-segment tendon-driven continuum robotic
arm, built on FashionStar HA8-U25-M serial bus servos. It replaces a
pose-recorder style control GUI with real-time, coordinated motion control:
arm-level commands (`bend`, `s_shape`, `home`) are translated into
synchronized multi-turn position commands for all eight servos.

## Features

- **Synchronized multi-servo motion** — all servos receive targets and start
  moving from a single broadcast command (protocol command 0x19).
- **Antagonistic pair enforcement** — the two tendons of each opposing pair
  are guaranteed symmetric about the neutral position by construction.
- **Inter-segment coupling compensation** — bending the lower segment
  parasitically tightens the upper tendons; a calibrated coefficient
  (`kappa`) feeds the upper tendons corrective travel to cancel the effect.
- **Safety layer** — per-servo travel limits plus current, temperature and
  voltage supervision, checked before and during motion.
- **Hardware-independence** — a simulator backend implements the full servo
  bus in software, so all arm logic is developed and tested without hardware.
  Windows and Linux are both supported (only the serial port name differs).

## Repository layout

```
tdcr_arm/
  config.py     <- arm-specific parameters (servo IDs, pair map, gains, kappa, limits)
  backend.py    <- RealBackend (FashionStar SDK + USB adapter) | SimBackend
  arm.py        <- Arm API: bend / s_shape / home / emergency_stop
bench_test.py   <- single-servo diagnostic and ID assignment tool
demo_sim.py     <- motion demo running against the simulator
test_arm.py     <- invariant test suite (no hardware required)
```

## Installation

```bash
pip install -r requirements.txt     # pyserial + fashionstar-uart-sdk
```

## Quick start (simulator)

```bash
python3 test_arm.py    # invariant tests: pairing, synchronization, safety
python3 demo_sim.py    # example motions with printed servo targets
```

## Hardware commissioning

Hardware: HA8-U25-M servos, a TTL/USB bus adapter (e.g. UC-01), and a
6.0–8.4 V supply sized for the servo count (up to 3 A peak per servo;
do not power servos from USB).

1. **Single-servo diagnostic** (one servo connected):
   `python3 bench_test.py --port COM5` (Windows) or
   `python3 bench_test.py --port /dev/ttyUSB0` (Linux).
   Checks communication, feedback readout and multi-turn positioning.
2. **Bus ID assignment** (one servo connected at a time):
   `python3 bench_test.py --port <port> --assign-id <1..8>`.
   Convention: IDs 1–4 drive the upper segment, 5–8 the lower segment.
3. **Full-bus check**: daisy-chain all servos and verify every ID responds.
4. **Calibration** (values stored in `tdcr_arm/config.py`):
   - `neutral_offsets` — tendon just-taut position per servo;
   - `upper_gain` / `lower_gain` — servo degrees per degree of segment bend;
   - `spool_radius_mm` — measured spool geometry;
   - `kappa` — increased until a lower-segment-only bend no longer drags
     the arm tip (servo current readout serves as a tension indicator).
5. **First motions** — start with small angles (10–20°) and low speeds:
   ```python
   from tdcr_arm import Arm, ArmConfig, RealBackend
   arm = Arm(RealBackend("COM5"), ArmConfig())
   arm.home()
   arm.bend("upper", direction_deg=0, amount_deg=30)
   arm.s_shape(30, 30)
   arm.home()
   ```

## Safety notes

- Design loads around the servo's rated torque (3.4 kg·cm), not the
  momentary stall figure.
- `emergency_stop()` halts all servos while holding torque; releasing torque
  on a tensioned arm is unsafe and intentionally not the default.
- Validate all motion changes with `test_arm.py` and `demo_sim.py` before
  running them on hardware.

## 简要说明（中文）

本项目为 8 拉线、双段连续体机械臂的控制软件，基于 HA8-U25-M 总线舵机。
软件以“臂级”指令（弯曲方向/角度、S 形、回直）替代逐个舵机的手动调节，
并自动保证：对拉拉线对对称、8 舵机同步启停、下段弯曲时补偿上段拉线耦合、
运动前后进行限位/电流/温度安全检查。Windows 与 Linux 通用。

## License

MIT — see [LICENSE](LICENSE). Contributions: see [CONTRIBUTING.md](CONTRIBUTING.md).
