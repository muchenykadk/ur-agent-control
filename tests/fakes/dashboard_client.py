"""Fake Dashboard client for tests. FAKE_REMOTE=0 simulates Local mode."""
import os


class DashboardClient:
    def __init__(self, *a, **k): pass
    def connect(self): pass
    def disconnect(self): pass
    def isInRemoteControl(self): return os.environ.get("FAKE_REMOTE", "1") == "1"
    def polyscopeVersion(self): return "5.14.3 (fake)"
    def robotmode(self): return "Robotmode: RUNNING"
    def safetystatus(self): return "Safetystatus: NORMAL"
    def stop(self): pass
