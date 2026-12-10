"""Force-feedback test for a UR e-Series robot (standalone, without Claude).

  read  : READ-ONLY. Streams the flange force for N seconds (default 20).
          No motion. Robot powered on; Local mode is fine.
  touch : MOTION. Moves the TCP slowly along the tool's own Z axis (the
          direction the tool points) until the force rises by STOP_FORCE,
          stops, holds 1 s, then returns to the start pose.
          Needs Remote Control mode. Person at the pendant, hand on e-stop.

Usage (from the repo folder; robot address via UR_HOST, default 127.0.0.1 = URSim):
  set UR_HOST=192.168.x.x            (Windows)   /   export UR_HOST=192.168.x.x   (macOS/Linux)
  uv run scripts/test_force.py read 20
  uv run scripts/test_force.py touch
Logs: logs/force_<mode>_<timestamp>.csv
"""
import csv, datetime, math, os, pathlib, sys, time
import rtde_receive

HOST = os.environ.get("UR_HOST", "127.0.0.1")

# ---- hard limits for "touch" (review before changing) ----
MAX_TRAVEL = 0.030   # m   maximum travel along tool Z
SPEED      = 0.005   # m/s 5 mm/s approach
ACCEL      = 0.05    # m/s^2
STOP_FORCE = 15.0    # N   stop when |F - baseline| exceeds this (~1.5 kg)
RETURN_SPEED = 0.010 # m/s 10 mm/s back to start
# -----------------------------------------------------------

LOG_DIR = pathlib.Path(__file__).resolve().parent.parent / "logs"
LOG_DIR.mkdir(exist_ok=True)


def norm3(v):
    return math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)


def new_log(mode):
    path = LOG_DIR / f"force_{mode}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
    f = open(path, "w", newline="")
    w = csv.writer(f)
    w.writerow(["t_s", "tcp_x_m", "tcp_y_m", "tcp_z_m", "travel_mm",
                "Fx_N", "Fy_N", "Fz_N", "Tx_Nm", "Ty_Nm", "Tz_Nm", "dF_N"])
    return path, f, w


def baseline(rec, n=50):
    acc = [0.0] * 6
    for _ in range(n):
        f = rec.getActualTCPForce()
        acc = [a + b for a, b in zip(acc, f)]
        time.sleep(0.01)
    return [a / n for a in acc]


def check_ready(rec):
    mode, safety = rec.getRobotMode(), rec.getSafetyMode()
    if mode != 7:   # 7 = RUNNING (powered on, brakes released)
        sys.exit(f"Robot mode is {mode}, not RUNNING (7). Power on and release brakes first.")
    if safety != 1: # 1 = NORMAL
        sys.exit(f"Safety mode is {safety}, not NORMAL (1). Clear the stop on the pendant first.")


def cmd_read(seconds):
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    if rec.getRobotMode() < 5:
        print("Note: robot seems powered off -> forces will be meaningless. Power it on first.")
    print("Measuring baseline - don't touch the tool...")
    b = baseline(rec)
    path, f, w = new_log("read")
    print(f"Streaming {seconds} s. Push the tool gently in different directions.\n")
    print("     dFx     dFy     dFz    |dF| [N]")
    t0 = time.time(); i = 0; peak = 0.0
    try:
        while time.time() - t0 < seconds:
            F = rec.getActualTCPForce(); p = rec.getActualTCPPose()
            d = [F[k] - b[k] for k in range(6)]; m = norm3(d); peak = max(peak, m)
            w.writerow([f"{time.time()-t0:.3f}", *[f"{v:.5f}" for v in p[:3]], "0",
                        *[f"{v:.3f}" for v in d], f"{m:.3f}"])
            if i % 10 == 0:
                print(f"\r{d[0]:8.1f}{d[1]:8.1f}{d[2]:8.1f}{m:8.1f}   ", end="", flush=True)
            i += 1; time.sleep(0.01)
    finally:
        f.close(); rec.disconnect()
    print(f"\n\nPeak |dF| = {peak:.1f} N   Log: {path}")


def cmd_touch():
    import rtde_control
    rec = rtde_receive.RTDEReceiveInterface(HOST, 125.0)
    check_ready(rec)
    print(f"TOUCH TEST: tool moves up to {MAX_TRAVEL*1000:.0f} mm along tool Z at "
          f"{SPEED*1000:.0f} mm/s, stops at {STOP_FORCE:.0f} N, then returns.")
    print("Checklist: area clear | hand on e-stop | target 10-25 mm ahead of tool | Remote mode ON")
    if input("Type GO to start: ").strip() != "GO":
        sys.exit("Aborted.")

    ctl = rtde_control.RTDEControlInterface(HOST)  # needs Remote Control mode
    path, f, w = new_log("touch")
    contact = False; peak = 0.0; stop_travel = None
    try:
        ctl.zeroFtSensor(); time.sleep(0.3)
        b = baseline(rec, 25)
        start = rec.getActualTCPPose()
        target = ctl.poseTrans(start, [0, 0, MAX_TRAVEL, 0, 0, 0])
        ctl.moveL(target, SPEED, ACCEL, True)   # asynchronous: we monitor and may stop it
        t0 = time.time(); timeout = MAX_TRAVEL / SPEED + 5.0; started = False
        while True:
            F = rec.getActualTCPForce(); p = rec.getActualTCPPose()
            d = [F[k] - b[k] for k in range(6)]; m = norm3(d); peak = max(peak, m)
            travel = norm3([p[k] - start[k] for k in range(3)]) * 1000
            w.writerow([f"{time.time()-t0:.3f}", *[f"{v:.5f}" for v in p[:3]], f"{travel:.2f}",
                        *[f"{v:.3f}" for v in d], f"{m:.3f}"])
            if m > STOP_FORCE:
                ctl.stopL(2.0); contact = True; stop_travel = travel
                print(f"\nCONTACT: |dF| = {m:.1f} N at {travel:.1f} mm -> stopped")
                break
            prog = ctl.getAsyncOperationProgress()
            started = started or prog >= 0
            if (started and prog < 0) or travel >= MAX_TRAVEL * 1000 - 0.3:
                print(f"\nNo contact within {MAX_TRAVEL*1000:.0f} mm.")
                break
            if time.time() - t0 > timeout:
                ctl.stopL(2.0); print("\nTimeout -> stopped."); break
            print(f"\rtravel {travel:5.1f} mm   |dF| {m:5.1f} N   ", end="", flush=True)
            time.sleep(0.008)

        # hold 1 s and keep logging (read the scale now)
        t_hold = time.time()
        while time.time() - t_hold < 1.0:
            F = rec.getActualTCPForce(); p = rec.getActualTCPPose()
            d = [F[k] - b[k] for k in range(6)]; m = norm3(d); peak = max(peak, m)
            w.writerow([f"{time.time()-t0:.3f}", *[f"{v:.5f}" for v in p[:3]],
                        f"{norm3([p[k]-start[k] for k in range(3)])*1000:.2f}",
                        *[f"{v:.3f}" for v in d], f"{m:.3f}"])
            time.sleep(0.008)
        hold = m
        print(f"Holding force: {hold:.1f} N (= {hold/9.81*1000:.0f} g on a scale). Returning...")
        ctl.moveL(start, RETURN_SPEED, ACCEL)      # blocking return to start
    except KeyboardInterrupt:
        ctl.stopL(2.0); print("\nInterrupted -> stopped (robot left in place).")
    finally:
        f.close(); ctl.stopScript(); ctl.disconnect(); rec.disconnect()
    print(f"Peak |dF| = {peak:.1f} N   Contact: {contact}   "
          + (f"Stop at: {stop_travel:.1f} mm" if stop_travel is not None else "No stop"))
    print(f"Log: {path}")


if __name__ == "__main__":
    if len(sys.argv) < 2 or sys.argv[1] not in ("read", "touch"):
        sys.exit(__doc__)
    if sys.argv[1] == "read":
        cmd_read(float(sys.argv[2]) if len(sys.argv) > 2 else 20.0)
    else:
        cmd_touch()
