"""Set the ground plane in cell.json from the robot's CURRENT position and a measured distance.

1. Define "up" in cell.json -> directions_base first (see README, 'Calibrating directions').
2. Jog the robot so the lowest point of the tool/flange is above the floor; measure that distance.
3. uv run scripts/calibrate_floor.py --clearance-mm 230 [--host 192.168.x.x] [--min-clearance-mm 50]

Read-only on the robot (no motion). Writes cell.json (backup: cell.json.bak).
"""
import argparse, json, os, pathlib, shutil, sys
import rtde_receive

ROOT = pathlib.Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser()
ap.add_argument("--clearance-mm", type=float, required=True, help="measured distance TCP -> floor")
ap.add_argument("--min-clearance-mm", type=float, default=None)
ap.add_argument("--host", default=os.environ.get("UR_HOST", "127.0.0.1"))
ap.add_argument("--cell", default=os.environ.get("UR_CELL_FILE", ROOT / "cell.json"))
a = ap.parse_args()

cell_path = pathlib.Path(a.cell)
cell = json.loads(cell_path.read_text(encoding="utf-8"))
up = cell.get("directions_base", {}).get("up")
if not up:
    sys.exit("Define 'up' in cell.json -> directions_base first (unit vector in base frame).")

rec = rtde_receive.RTDEReceiveInterface(a.host, 125.0)
if rec.getRobotMode() < 5:
    sys.exit("Robot is powered off - power on so the pose is valid.")
p = rec.getActualTCPPose(); rec.disconnect()

height_along_up = sum(up[i] * p[i] * 1000 for i in range(3))
floor = cell.get("floor") or {}
floor.update({"up": up, "ground_mm": round(height_along_up - a.clearance_mm, 1)})
if a.min_clearance_mm is not None:
    floor["min_clearance_mm"] = a.min_clearance_mm
floor.setdefault("min_clearance_mm", 50)
floor["_comment"] = (f"Calibrated with TCP at ({p[0]*1000:.1f}, {p[1]*1000:.1f}, {p[2]*1000:.1f}) mm, "
                     f"{a.clearance_mm:.0f} mm above the floor.")
cell["floor"] = floor
shutil.copy2(cell_path, cell_path.with_suffix(".json.bak"))
cell_path.write_text(json.dumps(cell, indent=2), encoding="utf-8")
print(f"Floor set: ground_mm = {floor['ground_mm']}, min clearance {floor['min_clearance_mm']} mm.")
print("No restart needed: the server reads cell.json on every call.")
