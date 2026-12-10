# Safety

This software lets an AI agent request robot motion. Treat it like any other robot program: it is only as safe as the cell around it.

## Non-negotiable rules
- **A person at the pendant, hand on the e-stop, for every motion.** Remote Control mode — required for motion — can only be switched on at the pendant for exactly this reason.
- **Remote mode only while moving.** Switch back to Local when done. In Remote mode, any device on the network that can reach the robot could send commands (see network rules below).
- **Never contact a person.** Touch/force tests only against objects (sponge, scale, specimen).
- **No collision model.** Linear moves go in a straight line; joint moves (`go to <pose>`) follow a curved path and the elbow/wrist sweep through space. The person approving must see the path is clear.
- **The robot's safety configuration is the primary protection** (safety planes, force/speed/momentum limits, stopping time/distance). Configure it per your risk assessment. The software limits are deliberately tighter, not a replacement.
- **Approve each motion yourself.** In Claude Desktop, choose *Allow once* for `execute_plan` and `touch_test`, never *Always allow*.

## Network rules (UR cybersecurity guidance)
- Robot on a trusted, isolated network; change the default admin password.
- Enable only the services you need (RTDE, Dashboard, Primary/Secondary).
- Restrict inbound access to the gateway PC: Settings → Security → General → *Restrict inbound network access to this subnet* → the PC's IP (give the PC a fixed IP / DHCP reservation first, and test before applying).
- Do not expose the robot or this server to the internet. Remote/phone use goes through the Claude app on the gateway PC (or a VPN such as Tailscale), never via port forwarding.
- Prefer a cable between PC and robot network for motion; Wi-Fi drop-outs delay stop commands from the PC (the pendant e-stop is unaffected).

## Known limitations
- Workspace box and floor plane check the **TCP only**, not the rest of the arm.
- Force monitoring (default stop at 40 N) runs on the PC at ~100 Hz over the network; it is an extra layer, not a safety function.
- A wrong payload setting creates phantom forces when the tool rotates (≈10 N per 30° seen on a UR10e with a bare flange).
- Readings above the sensor range (UR10e: ±100 N, ±10 Nm) are unreliable.
- Tested on one UR10e (PolyScope 5.14.3). Re-validate on your robot, starting with 10–20 mm moves in open space.
