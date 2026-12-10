# ur-agent-control

Talk to a Universal Robots e-Series arm through Claude: read its state and force sensor, and move it with **planned, validated, human-approved** steps — from Claude Desktop or from your phone.

```
You:     "move up 2 cm"
Claude:  plans it -> "Straight-line move, 20 mm up at 20 mm/s, ~1.5 s. Approve?"
You:     "go"
Robot:   moves, checks force the whole way, reports where it ended (±0.1 mm)
```

It is a small [MCP](https://modelcontextprotocol.io) server in Python built on [`ur_rtde`](https://gitlab.com/sdurobotics/ur_rtde). Claude never sends robot code directly: every move goes through `plan → check → your approval → execute → verify`.

> ⚠️ **Safety first.** This software moves an industrial robot. It does **not** replace the robot's safety configuration, a risk assessment, or a person at the e-stop. Read [docs/SAFETY.md](docs/SAFETY.md) before the first motion.

Tested on: **UR10e, PolyScope 5.14.3**, Windows 11, Claude Desktop, Python 3.12, `ur_rtde` 1.6.6, `mcp` 2.3. Should work on other e-Series robots with PolyScope 5.x. PolyScope X is **not** tested (no Dashboard Server there).

---

## What you get

| Tool | Moves the robot? | What it does |
|---|---|---|
| `get_status` | no | version, power/safety/remote mode, joint angles, TCP pose |
| `read_force` | no | streams the flange force/torque sensor for up to 30 s; peaks, trace, CSV |
| `describe_cell` | no | limits, direction words, floor, named poses — Claude reads this first |
| `save_pose` | no | stores the current pose under a name ("remember this as home") |
| `plan_move` | no | plans a relative straight move/rotation (mm, deg); checks limits, workspace, floor |
| `plan_move_to_pose` | no | plans a joint move to a saved pose |
| `execute_plan` | **yes** | runs one approved plan once; force monitoring; logs CSV |
| `touch_test` | **yes** | slow guarded approach along the tool axis until a force threshold (5–20 N) |
| `stop_robot` | stops | Dashboard stop |

### Safety layers built in
1. **Plan first, then approve.** Claude shows a plain-language summary; you say "go". One approval = one plan; plans expire after 3 min and cannot be reused.
2. **Claude Desktop asks permission** before each motion tool call — choose *Allow once*, never *Always allow*, for `execute_plan` and `touch_test`.
3. **Remote Control mode required.** It can only be switched on at the teach pendant, so someone must be at the robot.
4. **Hard limits in `cell.json`** (not changeable from chat): default ≤ 100 mm / 30° per move, 20 mm/s (max 50), joint moves ≤ 90° per joint, force stop at 40 N, optional workspace box and floor plane.
5. **Robot's own safety limits checked** before every move (`isPoseWithinSafetyLimits`).
6. **Robot moved since planning?** → refused.
7. The robot's **safety configuration and e-stop** remain the primary protection.

---

## Installation

### 1. Prepare the robot (once) — see [docs/robot-setup.md](docs/robot-setup.md)
- Static IP on a trusted network; note the IP.
- Settings → Security → Services: enable **RTDE**, **Dashboard Server**, **Primary/Secondary client interfaces**.
- Settings → System → **Remote Control: Enable** (stay in *Local* mode except while moving).
- Correct **TCP** and **payload** for what is mounted (wrong payload = phantom forces when the tool rotates).
- Check the **safety configuration** (planes, limits) with the person responsible for the robot.

### 2. Install on the PC that is networked with the robot
Requirements: [uv](https://docs.astral.sh/uv/) (installs Python for you), git, [Claude Desktop](https://claude.ai/download).

```bash
git clone https://github.com/muchenykadk/ur-agent-control.git
cd ur-agent-control
uv sync
```
Windows without uv: `winget install --id astral-sh.uv -e`, then open a new terminal.

### 3. Test the connection (read-only, no motion)
```bash
uv run scripts/test_connection.py 192.168.x.x
```
You should see the PolyScope version, modes and 5 lines of joint angles / TCP pose (joint angles read 0 while powered off).

### 4. Create your cell configuration
```bash
# Windows
copy config\cell.example.json cell.json
# macOS / Linux
cp config/cell.example.json cell.json
```
Edit `cell.json`: write the `mounting_note`, adjust limits if needed. Leave `directions_base` empty until you have calibrated it (step 6).

### 5. Register the server in Claude Desktop
1. **Quit Claude Desktop completely** (tray / menu-bar icon → Quit — closing the window is not enough).
2. Run (with the project's own Python):
   ```bash
   # Windows
   .venv\Scripts\python.exe scripts\register_claude_desktop.py --host 192.168.x.x
   # macOS / Linux
   .venv/bin/python scripts/register_claude_desktop.py --host 192.168.x.x
   ```
   If it reports several config files: in Claude Desktop, **Settings → Developer → Edit Config** opens the folder of the one it actually uses — pass that with `--config <path>`.
3. Start Claude Desktop → **Settings → Developer**: `ur-robot` should show as *running*.
4. New chat: *"What is the robot's status?"*

The server uses the robot address from `UR_HOST` (set by the register script). Use `--host 127.0.0.1` for URSim.

### 6. Calibrate directions and floor (before using words like "up")
Base-frame axes depend on how the robot is mounted. **On a wall- or ceiling-mounted robot, base +Z is not up.**
1. Pendant → Installation → General → **Mounting**: note tilt and base rotation into `mounting_note`.
2. Work out the candidate "up" vector in the base frame (table mount: `[0,0,1]`). Verify it with a **20 mm test move** along that vector (ask Claude to plan it with explicit base axes) and watch which way the flange goes.
3. Enter the verified vectors in `cell.json → directions_base`, e.g. `"up": [0.70711, -0.70711, 0], "down": [-0.70711, 0.70711, 0]` (wall mount, 45° base rotation — our lab).
4. Jog the tool above the floor, measure the distance TCP → floor, then:
   ```bash
   uv run scripts/calibrate_floor.py --host 192.168.x.x --clearance-mm 230
   ```
   From now on no plan may bring the TCP closer than `min_clearance_mm` (default 50 mm) to the floor.

`cell.json` is re-read on every call — no restart needed after editing it.

---

## Using it

Power on the robot and release the brakes. Then, in Claude:

| You say | What happens |
|---|---|
| "status" / "where is the robot?" | `get_status` |
| "read the force for 15 s, I'll push the tool" | `read_force` — peaks per axis, trace, CSV |
| "remember this position as home" | `save_pose` |
| "move up 2 cm" | `plan_move` → summary → you say "go" → `execute_plan` |
| "rotate the tool 10° about its Z axis" | tool-frame rotation about the TCP |
| "go to home" | joint move to the saved pose (curved path — check around the elbow) |
| "touch test at 15 N" | slow approach along the tool axis until 15 N, hold 1 s, return |

**Tips**
- Switch the pendant to **Remote before** asking for a move — then "go" executes immediately instead of the plan expiring.
- Large moves are split automatically into ≤ 100 mm / ≤ 30° steps; you can approve a described sequence in one go ("move all steps").
- Back to **Local** mode when you're done.
- Every force reading and move is logged to `logs/*.csv` (time, TCP position, travel, force, torque) — ready for Excel, Grasshopper or Python.

Protocols: [docs/motion-protocol.md](docs/motion-protocol.md) · [docs/force-test-protocol.md](docs/force-test-protocol.md).

### Without Claude
```bash
uv run scripts/test_force.py read 20      # UR_HOST env var sets the robot IP
uv run scripts/test_force.py touch
```

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `Robot not reachable` | PC not on the robot network, controller off, or wrong `UR_HOST` |
| "Robot is in Local mode" | switch to Remote on the pendant (top right) |
| "Plan expired" | plans live 180 s — ask again, approve faster (switch to Remote first) |
| "Robot moved since planning" | someone jogged it — plan again |
| Tool not visible in Claude | Claude wasn't fully quit/restarted, or the entry went into a config file the app doesn't read → use `--config` (see step 5) |
| `No module named mcp.server.fastmcp` | old code for mcp 1.x; this repo uses `mcp>=2.3` (`MCPServer`) |
| Force jumps 10+ N whenever the tool **rotates** | payload setting doesn't match the mounted tool — fix Installation → General → Payload |
| Forces > 100 N | beyond the UR10e sensor range (±100 N) — values unreliable |
| Joint angles all 0 | robot powered off |

---

## Development

```bash
uv sync --group dev
uv run pytest
```
Tests run against a fake robot in `tests/fakes/` (no hardware): pose maths (incl. rotations near 180°), floor/workspace checks, and the full MCP plan → approve → execute cycle, Local-mode refusal and force stop.

Files

| Path | Purpose |
|---|---|
| `ur_mcp_server.py` | MCP server (all tools) |
| `motion.py` | pose maths, cell config, named poses, plan store |
| `config/cell.example.json` | template for `cell.json` (site-specific, git-ignored) |
| `scripts/` | connection test, force test, Claude Desktop registration, floor calibration |
| `docs/` | safety, robot setup, protocols, architecture |

`cell.json`, `poses.json` and `logs/` are site-specific and **git-ignored** — never commit them.

## Acknowledgements
Built on [`ur_rtde`](https://gitlab.com/sdurobotics/ur_rtde) (SDU Robotics, MIT) and the [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk) (MIT). Safety patterns (dry-run planning, pre-move checks, no raw script) inspired by [SMEAC/mcp_ur](https://github.com/SMEAC/mcp_ur).

## License
MIT — see [LICENSE](LICENSE).
