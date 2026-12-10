"""Fake ur_rtde control interface for tests."""
import math, time
from rtde_receive import S, cur


class RTDEControlInterface:
    def __init__(self, *a, **k): pass
    def isPoseWithinSafetyLimits(self, p): return True
    def isJointsWithinSafetyLimits(self, q): return True
    def moveL(self, p, v=0.25, a=1.2, asynchronous=False):
        d = math.dist(S.pose[:3], p[:3]); dur = max(0.2, d / v)
        S.mv = ("L", time.time(), list(S.pose), list(p), dur)
        S.q = [S.q[0] + 0.2] + S.q[1:]
        if not asynchronous:
            time.sleep(dur); cur()
        return True
    def moveJ(self, q, v=1.05, a=1.4, asynchronous=False):
        d = max(abs(x - y) for x, y in zip(S.q, q)); dur = max(0.2, d / v)
        S.mv = ("J", time.time(), list(S.q), list(q), dur)
        if not asynchronous:
            time.sleep(dur); cur()
        return True
    def stopL(self, a=10.0, asynchronous=False): cur(); S.mv = None
    def stopJ(self, a=10.0, asynchronous=False): cur(); S.mv = None
    def getAsyncOperationProgress(self): cur(); return 0 if S.mv else -2
    def zeroFtSensor(self): return True
    def poseTrans(self, p_from, p_from_to):
        import motion as M
        return M.relative_target(p_from, "tool", [v * 1000 for v in p_from_to[:3]], [0, 0, 0])
    def stopScript(self): pass
    def disconnect(self): pass
