"""Pose math, cell config, named poses and plan store for the motion tools (no robot I/O here)."""
import json, math, os, pathlib, time, uuid

HERE = pathlib.Path(__file__).parent
CELL_FILE = pathlib.Path(os.environ.get("UR_CELL_FILE", HERE / "cell.json"))
POSES_FILE = pathlib.Path(os.environ.get("UR_POSES_FILE", HERE / "poses.json"))


def load_cell():
    if not CELL_FILE.exists():
        raise FileNotFoundError(
            f"{CELL_FILE} not found. Copy config/cell.example.json to cell.json and edit it (see README).")
    return json.loads(CELL_FILE.read_text(encoding="utf-8"))


def load_poses():
    return json.loads(POSES_FILE.read_text(encoding="utf-8")) if POSES_FILE.exists() else {}


def save_poses(p):
    POSES_FILE.write_text(json.dumps(p, indent=2), encoding="utf-8")


# ---------- rotation math (UR poses: [x,y,z, rx,ry,rz], axis-angle) ----------
def rv2m(r):
    th = math.sqrt(sum(v * v for v in r))
    if th < 1e-12:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    kx, ky, kz = (v / th for v in r); c, s, C = math.cos(th), math.sin(th), 1 - math.cos(th)
    return [[c + kx*kx*C, kx*ky*C - kz*s, kx*kz*C + ky*s],
            [ky*kx*C + kz*s, c + ky*ky*C, ky*kz*C - kx*s],
            [kz*kx*C - ky*s, kz*ky*C + kx*s, c + kz*kz*C]]


def m2rv(R):
    """Rotation matrix -> axis-angle via quaternion (Shepperd), robust near 0 and 180 deg."""
    t = R[0][0] + R[1][1] + R[2][2]
    if t > 0:
        S = math.sqrt(t + 1.0) * 2; w = 0.25 * S
        x = (R[2][1] - R[1][2]) / S; y = (R[0][2] - R[2][0]) / S; z = (R[1][0] - R[0][1]) / S
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        S = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2; w = (R[2][1] - R[1][2]) / S
        x = 0.25 * S; y = (R[0][1] + R[1][0]) / S; z = (R[0][2] + R[2][0]) / S
    elif R[1][1] > R[2][2]:
        S = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2; w = (R[0][2] - R[2][0]) / S
        x = (R[0][1] + R[1][0]) / S; y = 0.25 * S; z = (R[1][2] + R[2][1]) / S
    else:
        S = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2; w = (R[1][0] - R[0][1]) / S
        x = (R[0][2] + R[2][0]) / S; y = (R[1][2] + R[2][1]) / S; z = 0.25 * S
    if w < 0: w, x, y, z = -w, -x, -y, -z
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12: return [0.0, 0.0, 0.0]
    th = 2 * math.atan2(n, w)
    return [th * x / n, th * y / n, th * z / n]


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mt(A):
    return [[A[j][i] for j in range(3)] for i in range(3)]


def mv(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def rot_xyz_deg(rx, ry, rz):
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    Rx = [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]
    Ry = [[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]]
    Rz = [[math.cos(c), -math.sin(c), 0], [math.sin(c), math.cos(c), 0], [0, 0, 1]]
    return mm(mm(Rx, Ry), Rz)


def angle_between_deg(p1, p2):
    R = mm(mt(rv2m(p1[3:])), rv2m(p2[3:]))
    return math.degrees(math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2))))


def dist_mm(p1, p2):
    return 1000 * math.sqrt(sum((p1[i] - p2[i]) ** 2 for i in range(3)))


def relative_target(start, frame, d_mm, r_deg):
    """Translation d_mm (in base or tool frame) + rotation r_deg (always about the TOOL's own axes,
    applied X then Y then Z, rotating about the TCP)."""
    R0 = rv2m(start[3:]); d = [v / 1000 for v in d_mm]
    dp = d if frame == "base" else mv(R0, d)
    R1 = mm(R0, rot_xyz_deg(*r_deg))
    return [start[0] + dp[0], start[1] + dp[1], start[2] + dp[2], *m2rv(R1)]


def height_above_ground_mm(pose, cell):
    f = cell.get("floor")
    if not f or f.get("ground_mm") is None: return None
    return sum(f["up"][i] * pose[i] * 1000 for i in range(3)) - f["ground_mm"]


def workspace_violations(pose, cell):
    out = []
    h = height_above_ground_mm(pose, cell)
    if h is not None and h < cell["floor"]["min_clearance_mm"]:
        out.append(f"TCP would be {h:.0f} mm above ground < min clearance {cell['floor']['min_clearance_mm']} mm")
    for i, ax in enumerate("xyz"):
        lo, hi = cell["workspace_base_mm"][ax]; v = pose[i] * 1000
        if lo is not None and v < lo: out.append(f"{ax}={v:.0f} mm < min {lo}")
        if hi is not None and v > hi: out.append(f"{ax}={v:.0f} mm > max {hi}")
    return out


# ---------- plan store (in memory; plans expire) ----------
PLANS = {}


def new_plan(**kw):
    pid = uuid.uuid4().hex[:6]; PLANS[pid] = dict(kw, created=time.time()); return pid
