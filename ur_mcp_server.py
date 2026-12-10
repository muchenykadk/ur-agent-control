"""ur-agent-control: MCP server that lets an AI agent (e.g. Claude Desktop) read and move a
Universal Robots e-Series arm through validated, human-approved steps.

Robot address: environment variable UR_HOST (default 127.0.0.1 = URSim on this PC).

Read-only tools : get_status, read_force, describe_cell, save_pose, plan_move, plan_move_to_pose
Motion tools    : execute_plan, touch_test, stop_robot
Motion only works in Remote Control mode, which can only be switched on at the teach
pendant (= someone is physically at the robot). Limits live in cell.json and in the
constants below; they cannot be changed through the tools.
Nothing is printed to stdout (stdout is the MCP channel).
"""
import csv, datetime, math, os, pathlib, socket, time
from mcp.server.mcpserver import MCPServer  # mcp >= 2.0 (was FastMCP in 1.x)
import rtde_receive, dashboard_client

HOST = os.environ.get("UR_HOST", "127.0.0.1")
LOG_DIR = pathlib.Path(__file__).with_name("logs"); LOG_DIR.mkdir(exist_ok=True)

# ---- hard limits for touch_test (only changeable here, not from chat) ----
TOUCH_MAX_TRAVEL_MM = 30.0
TOUCH_SPEED = 0.005        # m/s  (5 mm/s)
TOUCH_ACCEL = 0.05         # m/s^2
TOUCH_FORCE_MIN, TOUCH_FORCE_MAX = 5.0, 20.0   # N, allowed stop thresholds
RETURN_SPEED = 0.010       # m/s
READ_MAX_S = 30.0
# ---------------------------------------------------------------------------

INSTRUCTIONS = """Protocol for moving the robot from natural language:
1. Call describe_cell first: limits, frames, direction words, named poses.
2. Translate the request into ONE small move: plan_move (relative, mm/deg) or plan_move_to_pose (named pose).
   Units are always mm and degrees. If direction, distance, frame or target is ambiguous, ask - never guess.
   Direction words (up, down, left...) ONLY if defined in the cell's directions_base; otherwise ask.
   The base frame depends on how the robot is mounted (see mounting_note) - never assume base +Z is up.
   'forward/in' along the tool = tool frame +Z (the direction the tool points).
3. Show the user the plan summary in plain words and ask for explicit approval.
4. Only after the user says go/yes for THAT plan_id: call execute_plan. One approval = one plan.
5. Report the result (final position, any contact stop). Never chain several moves without approval for each.
The person at the robot can always stop it with the pendant e-stop. Remote Control mode (set at the pendant)
is required for any motion."""

mcp = MCPServer("ur-agent-control", instructions=INSTRUCTIONS)


def _reachable():
    try:
        socket.create_connection((HOST, 29999), timeout=2).close(); return True
    except OSError:
        return False


UNREACHABLE = {"reachable": False,
               "hint": "Robot not reachable. Is this PC on the robot network "
                       "and is the controller switched on? Check UR_HOST."}


def _n3(v): return math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)


def _baseline(rec, n=50):
    acc = [0.0] * 6
    for _ in range(n):
        acc = [a + b for a, b in zip(acc, rec.getActualTCPForce())]; time.sleep(0.01)
    return [a / n for a in acc]


def _log(mode):
    path = LOG_DIR / f"force_{mode}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
    f = open(path, "w", newline=""); w = csv.writer(f)
    w.writerow(["t_s", "tcp_x_m", "tcp_y_m", "tcp_z_m", "travel_mm",
                "Fx_N", "Fy_N", "Fz_N", "Tx_Nm", "Ty_Nm", "Tz_Nm", "dF_N"])
    return path, f, w


@mcp.tool()
def get_status() -> dict:
    """Snapshot of the robot: PolyScope version, remote/robot/safety mode,
    joint angles (rad) and TCP pose (m, axis-angle rad) in the base frame.
    Joint angles read 0 while the robot is powered off."""
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    dash = dashboard_client.DashboardClient(HOST); dash.connect()
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    try:
        return {"host": HOST, "polyscope": dash.polyscopeVersion(),
                "remote_control": dash.isInRemoteControl(),
                "robot_mode": dash.robotmode(), "safety_status": dash.safetystatus(),
                "q_rad": rec.getActualQ(), "tcp_pose": rec.getActualTCPPose()}
    finally:
        rec.disconnect(); dash.disconnect()


@mcp.tool()
def read_force(seconds: float = 10.0) -> dict:
    """READ-ONLY, no motion. Measures a baseline (tool must be untouched for
    the first 0.5 s), then streams the flange force for `seconds` (max 30).
    Returns force change vs baseline in N (base frame): peak per axis, peak
    magnitude and when it occurred, plus a 4 Hz trace. Full 100 Hz data is
    saved as CSV. Robot must be powered on for meaningful values."""
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    seconds = max(1.0, min(float(seconds), READ_MAX_S))
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    try:
        mode = rec.getRobotMode()
        b = _baseline(rec)
        path, f, w = _log("read")
        t0 = time.time(); i = 0
        peak = {"Fx": 0.0, "Fy": 0.0, "Fz": 0.0}; pmag, pmag_t = 0.0, 0.0; trace = []
        while time.time() - t0 < seconds:
            F = rec.getActualTCPForce(); p = rec.getActualTCPPose(); t = time.time() - t0
            d = [F[k] - b[k] for k in range(6)]; m = _n3(d)
            for k, name in enumerate(("Fx", "Fy", "Fz")):
                if abs(d[k]) > abs(peak[name]): peak[name] = d[k]
            if m > pmag: pmag, pmag_t = m, t
            w.writerow([f"{t:.3f}", *[f"{v:.5f}" for v in p[:3]], "0",
                        *[f"{v:.3f}" for v in d], f"{m:.3f}"])
            if i % 25 == 0:
                trace.append([round(t, 2), round(d[0], 1), round(d[1], 1), round(d[2], 1), round(m, 1)])
            i += 1; time.sleep(0.01)
        f.close()
        return {"robot_mode": mode,
                "note": "robot powered off - values meaningless" if mode < 5 else "ok",
                "seconds": round(seconds, 1), "samples": i,
                "peak_N": {k: round(v, 1) for k, v in peak.items()},
                "peak_magnitude_N": round(pmag, 1), "peak_at_s": round(pmag_t, 2),
                "trace_columns": ["t_s", "dFx", "dFy", "dFz", "|dF|"], "trace_4Hz": trace,
                "csv": str(path)}
    finally:
        rec.disconnect()


@mcp.tool()
def touch_test(stop_force_n: float = 15.0) -> dict:
    """MOTION. Guarded touch: moves the TCP along the tool's own Z axis (the
    direction the tool points) at 5 mm/s for at most 30 mm, stops as soon as
    the force rises by `stop_force_n` (clamped to 5-20 N), holds 1 s, then
    returns to the start pose at 10 mm/s. Requires: robot RUNNING, safety
    NORMAL, Remote Control mode (switched on at the pendant). Before calling,
    confirm with the user that the area is clear, someone is at the e-stop and
    the target (e.g. sponge on a scale) is 10-25 mm ahead of the tool."""
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    stop_force = max(TOUCH_FORCE_MIN, min(float(stop_force_n), TOUCH_FORCE_MAX))
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    dash = dashboard_client.DashboardClient(HOST); dash.connect()
    try:
        if rec.getRobotMode() != 7:
            return {"ok": False, "reason": "Robot not RUNNING: power on and release brakes on the pendant."}
        if rec.getSafetyMode() != 1:
            return {"ok": False, "reason": "Safety mode not NORMAL: clear the stop on the pendant."}
        if not dash.isInRemoteControl():
            return {"ok": False, "reason": "Robot is in Local mode. Switch to Remote on the pendant (top right) to allow this test."}
    finally:
        dash.disconnect()

    import rtde_control
    ctl = rtde_control.RTDEControlInterface(HOST)
    path, f, w = _log("touch")
    contact, peak, stop_travel, result = False, 0.0, None, "no contact within limit"
    try:
        ctl.zeroFtSensor(); time.sleep(0.3)
        b = _baseline(rec, 25)
        start = rec.getActualTCPPose()
        max_travel = TOUCH_MAX_TRAVEL_MM / 1000
        target = ctl.poseTrans(start, [0, 0, max_travel, 0, 0, 0])
        ctl.moveL(target, TOUCH_SPEED, TOUCH_ACCEL, True)
        t0 = time.time(); timeout = max_travel / TOUCH_SPEED + 5.0; started = False

        def sample():
            F = rec.getActualTCPForce(); p = rec.getActualTCPPose()
            d = [F[k] - b[k] for k in range(6)]; m = _n3(d)
            tr = _n3([p[k] - start[k] for k in range(3)]) * 1000
            w.writerow([f"{time.time()-t0:.3f}", *[f"{v:.5f}" for v in p[:3]], f"{tr:.2f}",
                        *[f"{v:.3f}" for v in d], f"{m:.3f}"])
            return m, tr

        while True:
            m, travel = sample(); peak = max(peak, m)
            if m > stop_force:
                ctl.stopL(2.0); contact, stop_travel, result = True, travel, "contact -> stopped"; break
            prog = ctl.getAsyncOperationProgress(); started = started or prog >= 0
            if (started and prog < 0) or travel >= TOUCH_MAX_TRAVEL_MM - 0.3:
                break
            if time.time() - t0 > timeout:
                ctl.stopL(2.0); result = "timeout -> stopped"; break
            time.sleep(0.008)
        th = time.time()
        while time.time() - th < 1.0:
            hold, _ = sample(); peak = max(peak, hold); time.sleep(0.008)
        ctl.moveL(start, RETURN_SPEED, TOUCH_ACCEL)
        return {"ok": True, "result": result, "contact": contact,
                "stop_threshold_N": stop_force,
                "stop_depth_mm": round(stop_travel, 1) if stop_travel is not None else None,
                "holding_force_N": round(hold, 1),
                "holding_force_as_grams": round(hold / 9.81 * 1000),
                "peak_force_N": round(peak, 1), "returned_to_start": True, "csv": str(path),
                "reminder": "Switch the pendant back to Local mode when done."}
    except Exception as e:
        try: ctl.stopL(2.0)
        except Exception: pass
        return {"ok": False, "reason": f"error during test, robot stopped: {e}", "csv": str(path)}
    finally:
        f.close()
        try: ctl.stopScript(); ctl.disconnect()
        except Exception: pass
        rec.disconnect()


# =========================== motion tools ===========================
import motion as M


def _preflight(rec, need_remote=True):
    if rec.getRobotMode() != 7:
        return "Robot not RUNNING: power on and release brakes on the pendant."
    if rec.getSafetyMode() != 1:
        return "Safety mode not NORMAL: clear the stop on the pendant."
    if need_remote:
        dash = dashboard_client.DashboardClient(HOST); dash.connect()
        try:
            if not dash.isInRemoteControl():
                return "Robot is in Local mode. Switch to Remote on the pendant (top right) to allow motion."
        finally:
            dash.disconnect()
    return None


def _fmt(p):
    return {"x_mm": round(p[0]*1000, 1), "y_mm": round(p[1]*1000, 1), "z_mm": round(p[2]*1000, 1),
            "rx": round(p[3], 4), "ry": round(p[4], 4), "rz": round(p[5], 4)}


@mcp.tool()
def describe_cell() -> dict:
    """Read the cell configuration: motion limits, workspace box, direction words,
    named poses, and frame conventions. Call this before planning any motion."""
    cell = M.load_cell(); poses = M.load_poses()
    return {"limits": cell["limits"],
            "workspace_base_mm": {k: v for k, v in cell["workspace_base_mm"].items() if not k.startswith("_")},
            "directions_base": {k: v for k, v in cell["directions_base"].items() if not k.startswith("_")},
            "mounting_note": cell.get("mounting_note", ""),
            "floor": {k: v for k, v in (cell.get("floor") or {}).items() if not k.startswith("_")},
            "named_poses": {n: {"note": v.get("note", ""), **_fmt(v["tcp_pose"])} for n, v in poses.items()},
            "conventions": {
                "base_frame": "Robot base axes as on the pendant Move tab. Their relation to the room depends on the mounting (see mounting_note); base +Z is only 'up' for a floor/table mount. Use only direction words defined in directions_base; otherwise ask the user and use explicit base axes.",
                "tool_frame": "Tool: +Z = direction the tool points. Rotations rx/ry/rz are about the TOOL axes, around the TCP.",
                "units": "mm and degrees in plans; poses returned in mm + axis-angle (rad)."}}


@mcp.tool()
def save_pose(name: str, note: str = "", overwrite: bool = False) -> dict:
    """Store the robot's CURRENT pose (jogged on the pendant) under a name, for later
    plan_move_to_pose. Read-only: no motion. Robot must be powered on."""
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    try:
        if rec.getRobotMode() < 5:
            return {"ok": False, "reason": "Robot powered off: joint angles unknown. Power on first."}
        poses = M.load_poses()
        if name in poses and not overwrite:
            return {"ok": False, "reason": f"Pose '{name}' exists. Ask the user before overwriting."}
        p, q = rec.getActualTCPPose(), rec.getActualQ()
        poses[name] = {"tcp_pose": p, "q": q, "note": note, "saved": time.strftime("%Y-%m-%d %H:%M")}
        M.save_poses(poses)
        return {"ok": True, "saved": name, **_fmt(p)}
    finally:
        rec.disconnect()


@mcp.tool()
def plan_move(frame: str = "base", dx_mm: float = 0, dy_mm: float = 0, dz_mm: float = 0,
              rx_deg: float = 0, ry_deg: float = 0, rz_deg: float = 0,
              speed_mm_s: float | None = None) -> dict:
    """PLAN ONLY, no motion. Relative straight-line move from the current pose.
    frame='base' (robot base axes) or 'tool' (tool axes, +Z = where the tool points).
    Rotations are always about the tool's own axes around the TCP. Checks step limits
    and workspace. Returns a plan_id and a summary to show the user for approval.
    No collision check: the straight-line path must be visibly clear."""
    if frame not in ("base", "tool"):
        return {"ok": False, "reason": "frame must be 'base' or 'tool'"}
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    cell = M.load_cell(); L = cell["limits"]
    speed = float(speed_mm_s or L["default_speed_mm_s"])
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    try:
        if rec.getRobotMode() < 5:
            return {"ok": False, "reason": "Robot powered off. Power on first."}
        start = rec.getActualTCPPose()
    finally:
        rec.disconnect()
    target = M.relative_target(start, frame, [dx_mm, dy_mm, dz_mm], [rx_deg, ry_deg, rz_deg])
    dist, ang = M.dist_mm(start, target), M.angle_between_deg(start, target)
    problems = []
    if dist > L["max_translation_mm"]: problems.append(f"translation {dist:.0f} mm > limit {L['max_translation_mm']} mm")
    if ang > L["max_rotation_deg"]: problems.append(f"rotation {ang:.0f} deg > limit {L['max_rotation_deg']} deg")
    if speed > L["max_speed_mm_s"]: problems.append(f"speed {speed:.0f} mm/s > limit {L['max_speed_mm_s']} mm/s")
    if dist < 0.1 and ang < 0.05: problems.append("move is zero")
    problems += M.workspace_violations(target, cell)
    if problems:
        return {"ok": False, "reasons": problems, "hint": "Split into smaller steps or adjust; limits live in cell.json."}
    duration = max(dist / speed, ang / 10.0) + 0.5
    pid = M.new_plan(kind="linear", start=start, target=target, speed=speed / 1000,
                     accel=L["accel_mm_s2"] / 1000, duration=duration)
    return {"ok": True, "plan_id": pid,
            "summary": (f"Straight-line move in {frame} frame: d=({dx_mm:g}, {dy_mm:g}, {dz_mm:g}) mm, "
                        f"rot=({rx_deg:g}, {ry_deg:g}, {rz_deg:g}) deg -> {dist:.1f} mm / {ang:.1f} deg "
                        f"at {speed:.0f} mm/s, ~{duration:.1f} s. Path not collision-checked."),
            "start": _fmt(start), "target": _fmt(target),
            "valid_for_s": L["plan_valid_s"],
            "next": "Show this to the user; call execute_plan only after explicit approval."}


@mcp.tool()
def plan_move_to_pose(name: str, speed_deg_s: float | None = None) -> dict:
    """PLAN ONLY, no motion. Joint move from the current position to a saved named pose.
    Refuses if any joint would rotate more than the cell limit. Returns plan_id + summary.
    Joint moves follow a curved tool path: the user must check the space around the arm."""
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    cell = M.load_cell(); L = cell["limits"]; poses = M.load_poses()
    if name not in poses:
        return {"ok": False, "reason": f"No pose '{name}'. Known: {sorted(poses)}"}
    speed = min(float(speed_deg_s or L["joint_speed_deg_s"]), L["joint_speed_deg_s"])
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    try:
        if rec.getRobotMode() < 5:
            return {"ok": False, "reason": "Robot powered off. Power on first."}
        q0, p0 = rec.getActualQ(), rec.getActualTCPPose()
    finally:
        rec.disconnect()
    q1, p1 = poses[name]["q"], poses[name]["tcp_pose"]
    dq = [math.degrees(b - a) for a, b in zip(q0, q1)]; maxdq = max(abs(v) for v in dq)
    problems = []
    if maxdq > L["max_joint_change_deg"]:
        problems.append(f"a joint would turn {maxdq:.0f} deg > limit {L['max_joint_change_deg']} deg")
    problems += M.workspace_violations(p1, cell)
    if maxdq < 0.05: problems.append("already at this pose")
    if problems:
        return {"ok": False, "reasons": problems}
    duration = maxdq / speed + 1.0
    pid = M.new_plan(kind="joint", start=p0, start_q=q0, target=p1, target_q=q1,
                     speed=math.radians(speed), accel=math.radians(40), duration=duration)
    return {"ok": True, "plan_id": pid,
            "summary": (f"Joint move to '{name}': largest joint change {maxdq:.1f} deg at {speed:.0f} deg/s, "
                        f"~{duration:.1f} s; TCP travels {M.dist_mm(p0, p1):.0f} mm (curved path, not collision-checked)."),
            "joint_changes_deg": [round(v, 1) for v in dq], "start": _fmt(p0), "target": _fmt(p1),
            "valid_for_s": L["plan_valid_s"],
            "next": "Show this to the user; call execute_plan only after explicit approval."}


@mcp.tool()
def execute_plan(plan_id: str) -> dict:
    """MOTION. Executes a plan from plan_move / plan_move_to_pose. ONLY call after the user
    explicitly approved this exact plan in chat. Refuses if the plan expired, the robot moved
    since planning, it isn't in Remote mode, or the target violates the robot's own safety
    limits. Stops the move if an unexpected force above the cell's contact_stop_N appears."""
    cell = M.load_cell(); L = cell["limits"]
    plan = M.PLANS.get(plan_id)
    if plan is None:
        return {"ok": False, "reason": "Unknown or already used plan_id. Plan again."}
    if time.time() - plan["created"] > L["plan_valid_s"]:
        M.PLANS.pop(plan_id, None)
        return {"ok": False, "reason": "Plan expired. Plan again and get approval again."}
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    reason = _preflight(rec)
    if reason:
        rec.disconnect(); return {"ok": False, "reason": reason}
    now = rec.getActualTCPPose()
    if (M.dist_mm(now, plan["start"]) > L["start_tolerance_mm"]
            or M.angle_between_deg(now, plan["start"]) > L["start_tolerance_deg"]):
        M.PLANS.pop(plan_id, None)
        rec.disconnect(); return {"ok": False, "reason": "Robot moved since planning. Plan again."}

    M.PLANS.pop(plan_id, None)   # one approval = one execution
    import rtde_control
    ctl = rtde_control.RTDEControlInterface(HOST)
    path, f, w = _log("move")
    stopped, why, peak = False, "completed", 0.0
    try:
        if plan["kind"] == "linear":
            if not ctl.isPoseWithinSafetyLimits(plan["target"]):
                return {"ok": False, "reason": "Target outside the robot's safety limits (planes/orientation/reach)."}
        else:
            if not ctl.isJointsWithinSafetyLimits(plan["target_q"]):
                return {"ok": False, "reason": "Target joints outside the robot's safety limits."}
        b = _baseline(rec, 25)
        if plan["kind"] == "linear":
            ctl.moveL(plan["target"], plan["speed"], plan["accel"], True)
        else:
            ctl.moveJ(plan["target_q"], plan["speed"], plan["accel"], True)
        t0 = time.time(); started = False; timeout = plan["duration"] * 2 + 5
        while True:
            F = rec.getActualTCPForce(); p = rec.getActualTCPPose()
            d = [F[k] - b[k] for k in range(6)]; m = _n3(d); peak = max(peak, m)
            w.writerow([f"{time.time()-t0:.3f}", *[f"{v:.5f}" for v in p[:3]],
                        f"{M.dist_mm(p, plan['start']):.2f}", *[f"{v:.3f}" for v in d], f"{m:.3f}"])
            if m > L["contact_stop_N"]:
                (ctl.stopL if plan["kind"] == "linear" else ctl.stopJ)(2.0)
                stopped, why = True, f"unexpected force {m:.0f} N -> stopped"; break
            prog = ctl.getAsyncOperationProgress(); started = started or prog >= 0
            if started and prog < 0:
                break
            if time.time() - t0 > timeout:
                (ctl.stopL if plan["kind"] == "linear" else ctl.stopJ)(2.0)
                stopped, why = True, "timeout -> stopped"; break
            time.sleep(0.008)
        time.sleep(0.2)
        end = rec.getActualTCPPose()
        return {"ok": not stopped, "result": why, "final": _fmt(end),
                "error_to_target_mm": round(M.dist_mm(end, plan["target"]), 2),
                "peak_force_N": round(peak, 1), "csv": str(path)}
    except Exception as e:
        try: ctl.stopL(2.0)
        except Exception: pass
        return {"ok": False, "reason": f"error, robot stopped: {e}", "csv": str(path)}
    finally:
        f.close()
        try: ctl.stopScript(); ctl.disconnect()
        except Exception: pass
        rec.disconnect()


@mcp.tool()
def stop_robot() -> dict:
    """Stop any running program/motion on the robot via the Dashboard (needs Remote mode).
    The pendant e-stop is always the primary stop."""
    if not _reachable():
        return {"host": HOST, **UNREACHABLE}
    dash = dashboard_client.DashboardClient(HOST); dash.connect()
    try:
        dash.stop(); return {"ok": True, "result": "stop sent"}
    except Exception as e:
        return {"ok": False, "reason": str(e)}
    finally:
        dash.disconnect()


if __name__ == "__main__":
    mcp.run()
