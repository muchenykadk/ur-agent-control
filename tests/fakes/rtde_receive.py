"""Fake ur_rtde receive interface: a tiny simulated robot for tests (no hardware)."""
import math, os, time


class S:
    pose = [0.5, 0.1, 0.3, math.pi, 0.0, 0.0]          # tool pointing down
    q = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
    mv = None   # (kind, t0, start, target, duration)


def cur():
    if S.mv:
        kind, t0, a, b, dur = S.mv
        f = min(1.0, (time.time() - t0) / dur)
        val = [x + (y - x) * f for x, y in zip(a, b)]
        if kind == "L":
            S.pose = val
        else:
            S.q = val
        if f >= 1.0:
            S.mv = None


class RTDEReceiveInterface:
    def __init__(self, *a, **k): pass
    def getRobotMode(self): return 7
    def getSafetyMode(self): return 1
    def getActualTCPPose(self): cur(); return list(S.pose)
    def getActualQ(self): cur(); return list(S.q)
    def getActualTCPForce(self):
        cur()
        hit = os.environ.get("FAKE_FORCE") == "1" and S.mv is not None and time.time() - S.mv[1] > 0.3
        return [0.0, 0.0, 55.0 if hit else 0.3, 0.0, 0.0, 0.0]
    def disconnect(self): pass
