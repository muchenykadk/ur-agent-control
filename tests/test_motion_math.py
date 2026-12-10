import math, random, sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import motion as M


def test_rotvec_roundtrip_including_180deg():
    random.seed(1)
    for _ in range(5000):
        ax = [random.gauss(0, 1) for _ in range(3)]; n = math.sqrt(sum(a * a for a in ax))
        th = random.choice([random.uniform(0, math.pi), math.pi - random.uniform(0, 1e-3), math.pi])
        R = M.rv2m([a / n * th for a in ax]); R2 = M.rv2m(M.m2rv(R))
        assert max(abs(R[i][j] - R2[i][j]) for i in range(3) for j in range(3)) < 1e-9


def test_relative_target_frames():
    start = [0.5, 0.1, 0.3, math.pi, 0, 0]            # tool Z points down (base -Z)
    assert abs(M.relative_target(start, "tool", [0, 0, 10], [0, 0, 0])[2] - 0.29) < 1e-9
    assert abs(M.relative_target(start, "base", [0, 0, 10], [0, 0, 0])[2] - 0.31) < 1e-9
    t = M.relative_target(start, "tool", [0, 0, 0], [0, 0, 30])
    assert abs(M.angle_between_deg(start, t) - 30) < 1e-6 and M.dist_mm(start, t) < 1e-9


def test_floor_and_workspace():
    cell = {"workspace_base_mm": {"x": [None, None], "y": [None, None], "z": [0, None]},
            "floor": {"up": [0, 0, 1], "ground_mm": 0.0, "min_clearance_mm": 50}}
    assert M.workspace_violations([0, 0, 0.2, 0, 0, 0], cell) == []
    assert any("above ground" in v for v in M.workspace_violations([0, 0, 0.03, 0, 0, 0], cell))
    cell["floor"]["ground_mm"] = None                     # disabled
    assert M.workspace_violations([0, 0, 0.03, 0, 0, 0], cell) == []
