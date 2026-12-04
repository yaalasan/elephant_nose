# Contributing

## Ground rules

1. **All tests must pass before committing.** Run `python3 test_arm.py` —
   these tests encode safety-critical invariants (antagonistic pair symmetry,
   servo travel limits). Merging code that breaks them can damage hardware.
2. **Validate motion changes in the simulator first** (`python3 demo_sim.py`)
   before running them on the physical arm.
3. **Do not commit machine-specific settings.** Serial port names
   (`COM5`, `/dev/ttyUSB0`) belong in `local_config.py` (git-ignored).
   Calibration values in `tdcr_arm/config.py` SHOULD be committed — they
   describe the arm itself and must be shared by all contributors.

## Workflow

1. `git pull` — start from the latest main.
2. `git checkout -b short-feature-name` — one branch per change.
3. Make the change, run the tests, and commit with a message explaining *why*.
4. `git push -u origin short-feature-name`, open a Pull Request, request a
   review from one teammate, then merge.
5. Changes that affect hardware behavior (limits, gains, protocol details)
   must be validated in the lab before merging.

## Reporting problems

Open an issue describing: the command issued, the observed behavior of the
software and the arm, and the complete terminal output. For hardware issues,
photos of the wiring are helpful.
