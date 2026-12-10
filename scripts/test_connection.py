"""Read-only connection test. Safe on the real robot: sends no motion.

  uv run scripts/test_connection.py 192.168.x.x
"""
import os, sys, time
import rtde_receive, dashboard_client

host = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("UR_HOST", "127.0.0.1")

dash = dashboard_client.DashboardClient(host)
dash.connect()
print("PolyScope      :", dash.polyscopeVersion())
print("Remote control :", dash.isInRemoteControl())
print("Robot mode     :", dash.robotmode())
print("Safety status  :", dash.safetystatus())

rec = rtde_receive.RTDEReceiveInterface(host, 125.0)
for _ in range(5):
    q = [round(v, 4) for v in rec.getActualQ()]          # joint angles, rad
    tcp = [round(v, 4) for v in rec.getActualTCPPose()]  # m + axis-angle rad
    print("q:", q, "| tcp:", tcp)
    time.sleep(0.2)
print("Note: joint angles read 0 while the robot is powered off.")

rec.disconnect()
dash.disconnect()
