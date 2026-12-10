# Force-feedback test protocol

Goal: verify the flange force/torque sensor and a guarded approach — the basis for contact detection and simple material tests (e.g. small 3-point bending specimens).

## Equipment
Kitchen scale (≥ 5 kg) with a sponge on it. Correct TCP and **payload** set on the robot.

## A — read-only (no motion)
Robot powered on; Local mode is fine.
Claude: *"read the force for 15 seconds, I'll push the tool"* — or `uv run scripts/test_force.py read 15`.
Don't touch the tool for the first 0.5 s (baseline), then push gently in one direction at a time for ~2 s each.
Expected (UR10e, measured): noise ≈ ±0.3 N per axis at rest; clear signal from ~2 N; pushes appear on the matching base axes.

## B — guarded touch (motion)
1. Tare the scale with the sponge; jog the tool to point straight down at it, 10–25 mm above.
2. Pendant → Remote; hand on e-stop.
3. Claude: *"touch test at 15 N"* — or `uv run scripts/test_force.py touch`.
4. Approach 5 mm/s (max 30 mm), stop at the threshold, hold 1 s (**read the scale now**), return.
5. Compare robot force with the scale (g × 9.81 / 1000 = N). UR10e spec accuracy ±5.5 N.
6. Pendant → Local.

## C — repeatability
Repeat B 3–5× from the same start; record stop depth, robot force, scale reading.

| Run | Stop depth [mm] | Robot [N] | Scale [g] | Scale [N] | Δ [N] |
|---|---|---|---|---|---|
| 1 | | | | | |

## Notes for bending tests
- Sensor range (UR10e) ±100 N, accuracy ±5.5 N → small/weak specimens only, comparative rather than certified results.
- Robot-reported deflection includes the arm's own compliance; calibrate against a rigid block or measure deflection externally.
- Use a cable connection for the PC, zero the sensor and check payload before each test, and shield against fragments.
