# Robot setup (PolyScope 5)

Menu paths for PolyScope 5.x; labels vary slightly between versions.

## Check
| What | Where |
|---|---|
| Software version | ☰ (top right) → About |
| Mounting (floor / wall / ceiling, tilt, base rotation) | Installation → General → Mounting |
| TCP of the mounted tool | Installation → General → TCP |
| Payload (mass, centre of gravity) | Installation → General → Payload |
| Installed URCaps (gripper etc.) | Settings → System → URCaps |
| Safety configuration | Installation → Safety (safety password) |

## Configure
1. **Network** — ☰ → Settings → System → Network: *Static Address*, e.g. `192.168.1.10 / 255.255.255.0`. Gateway/DNS only if the robot needs internet (usually not).
2. **Password** — ☰ → Settings → Password: change the default admin password.
3. **Services** — ☰ → Settings → Security → Services: enable *RTDE*, *Dashboard Server*, *Primary/Secondary client interfaces*; disable what you don't use.
4. **Remote Control** — ☰ → Settings → System → Remote Control → Enable. The mode switch (Local/Remote) is then at the top right of the screen.
5. **TCP and payload** — match what is actually mounted. For a bare flange: TCP all zeros, payload 0 kg. With a tool: enter its length/offset and weight (the payload wizard on the pendant improves force accuracy).
6. **Inbound restriction** — ☰ → Settings → Security → General → *Restrict inbound network access to this subnet*: the gateway PC's fixed IP. Test the connection before and after.
7. **Simulation switch** (bottom right): must be off ("Real Robot") for real motion.

## PC side
- PC on the same network as the robot; fixed IP or DHCP reservation for it.
- `ping <robot-ip>`, then `uv run scripts/test_connection.py <robot-ip>`.
- Windows: disable Wi-Fi power saving (Device Manager → adapter → Power Management) and set "never sleep when plugged in" if you use the robot from your phone through this PC.

## URSim (optional, for testing without the robot)
```bash
docker run --rm -it -e ROBOT_MODEL=UR10 -p 6080:6080 -p 29999:29999 -p 30001-30004:30001-30004 universalrobots/ursim_e-series:<your-polyscope-version>
```
Open http://localhost:6080/vnc.html, power on, enable Remote Control, and use `UR_HOST=127.0.0.1`.
