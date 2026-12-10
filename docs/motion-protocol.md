# Moving the robot by words — protocol

## One move = one approval
1. **Read the cell** — Claude calls `describe_cell`: limits, direction words, floor, named poses, mounting note.
2. **Translate the words into one small move**
   - relative move → `plan_move(frame, dx, dy, dz [mm], rx, ry, rz [deg], speed)`
   - named pose → `plan_move_to_pose(name)`
   - unclear unit, distance, direction, frame or target → Claude asks instead of guessing.
3. **Plan, no motion** — step limits, workspace box and floor are checked; a `plan_id` and a plain summary come back.
4. **Approve** — Claude shows the summary; you answer "go" (and *Allow once* in Claude Desktop). A described multi-step sequence may be approved as a whole; each step is still planned and checked separately, and the sequence stops on anything unusual.
5. **Execute** — `execute_plan` re-checks: plan unused and < 180 s old; robot RUNNING, safety NORMAL, **Remote mode**; robot not moved since planning (≤ 1 mm / 0.5°); target within the robot's own safety limits. During the move: force monitoring, stop above `contact_stop_N`. CSV log per move.
6. **Report** — final pose, error to target, peak force, stop reason.

## Vocabulary
| Words | Meaning |
|---|---|
| up, down, towards/away from the wall, left… | only words defined in `cell.json → directions_base` (base-frame unit vectors, verified on site) |
| forward / into the work (along the tool) | tool frame +Z = the direction the tool points |
| back / away from the work | tool frame −Z |
| tilt / rotate the tool by N° | rotation about the tool's own X/Y/Z axes, around the TCP |
| go to *name* | joint move to a saved pose (curved path) |
| remember this position as *name* | `save_pose` — no motion |

Units are always mm and degrees. "A bit" → Claude proposes a value (e.g. 10 mm) and waits.

## Default limits (`cell.json`)
≤ 100 mm translation and ≤ 30° rotation per move · 20 mm/s default, 50 mm/s max · joint moves 15°/s, ≤ 90° per joint · force stop 40 N · plans valid 180 s · optional workspace box and floor plane (TCP only).

## First session
1. Power on, release brakes; jog the tool into open space (≥ 150 mm free around it).
2. "Status." → "Remember this position as home."
3. Pendant → Remote.
4. Calibrate "up" with a 20 mm test move along explicit base axes (see README step 6).
5. "Move up 20 mm" → go → "move down 20 mm" → go → "go to home" → go.
6. Pendant → Local. Review `logs/move_*.csv`.
