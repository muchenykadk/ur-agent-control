# Architecture

```
Claude (desktop or phone chat linked to the PC)
   │  MCP tool calls (seconds)            plan → approve → execute
   ▼
Claude Desktop on the gateway PC ── starts ──► ur_mcp_server.py (stdio)
                                                 ├─ motion.py   pose maths, limits, plans
                                                 ├─ cell.json   site config (limits, directions, floor)
                                                 ├─ poses.json  named poses
                                                 └─ logs/       CSV per move / force reading
                                                 │
                                                 │  ur_rtde: RTDE (30004, 125–500 Hz), Dashboard (29999),
                                                 ▼  control script via Primary/Secondary interface
                                           UR e-Series controller (safety config, e-stop, Remote mode)
```

Two loops at different speeds:
- **Fast loop (PC ↔ robot):** RTDE state stream; moves are sent as whole paths (`moveL`/`moveJ`) and executed by the robot's own planner, so network jitter does not affect motion. The PC monitors force and stops the move if needed.
- **Slow loop (Claude ↔ server):** request/response tool calls. Claude never sits in the control loop and never sends URScript.

Design rules
1. One process owns the robot connection per call; no raw script tool.
2. Every motion: plan → validate → human approval → execute → verify.
3. Software limits are tighter than the robot's safety configuration, never a replacement.
4. Site-specific data (IP, directions, floor, poses, logs) stays out of the repository.

Possible extensions: approval web page with live 3D view (three.js + URDF) reachable via VPN; toolpath JSON import (e.g. from Grasshopper); collision-aware planning via the UR ROS 2 driver + MoveIt 2.
