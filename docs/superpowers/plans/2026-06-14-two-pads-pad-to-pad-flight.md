# Two-pad Pad-to-Pad Flight Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the active square-flight mission with a pad-to-pad hop: the x500 quad starts on top of one cylinder, takes off, cruises 10 m North, and lands on top of a second cylinder — viewable in the browser.

**Architecture:** A custom Gazebo world (`two_pads.sdf`) bakes two static cylinders into the scene; the drone is spawned resting on Pad A via `PX4_GZ_MODEL_POSE`. A new MAVSDK script (`pad_flight.py`) flies takeoff → cruise North → descend → land using PX4 local-NED, where `down=0` is the (equal) pad-top height. The container entrypoint selects the world with `-w two_pads` and runs the new script; everything else (PX4+Gazebo+noVNC) is unchanged.

**Tech Stack:** PX4 SITL (`/root/px4`), Gazebo Harmonic (`gz-sim8`), MAVSDK-Python, Docker Compose, noVNC.

---

## Domain note on "tests"

This is a simulation/infra project with no unit-test harness. "Tests" here are **static validation** (SDF schema check, Python compile) plus one **integration run** (build the image, fly the sim, assert specific log markers and the 3D view). Each task below has an explicit verification step in that spirit.

Key facts established from the base image (`jonasvautherin/px4-gazebo-headless:latest`):
- Worlds dir: `/root/px4/Tools/simulation/gz/worlds/` — PX4 loads `${PX4_GZ_WORLD}.sdf`.
- **The `<world name="...">` inside the SDF MUST equal the filename stem** (`two_pads`): PX4 addresses `/world/two_pads/scene/info`, `/world/two_pads/create`, etc. A mismatch makes the bridge time out.
- Drone spawn pose: `PX4_GZ_MODEL_POSE="x,y,z,roll,pitch,yaw"` in Gazebo ENU (`+X`=East, `+Y`=North, `+Z`=Up), read from the environment by `px4-rc.gzsim`.
- World selection: base entrypoint accepts `-w <world>` (and positional `HOST_API HOST_QGC`).

## File Structure

- **Create** `two_pads.sdf` — custom world: stock `default.sdf` contents + two cylinder models (`pad_a` green at `(0,0)`, `pad_b` red at `(0,10)`), world renamed to `two_pads`.
- **Create** `pad_flight.py` — MAVSDK mission: arm → takeoff → cruise North → descend over Pad B → land. One responsibility: drive the flight.
- **Modify** `run_mission.sh` — export `PX4_GZ_MODEL_POSE`, run `pad_flight.py`, pass `-w two_pads`.
- **Modify** `Dockerfile` — copy `two_pads.sdf` into the worlds dir; copy `pad_flight.py`.
- **Modify** `README.md` — describe the pad-to-pad hop.
- `square_flight.py` — unchanged, kept for reference.

---

### Task 1: Create the `two_pads.sdf` world

**Files:**
- Create: `/home/ubuntu/git/px4/two_pads.sdf`

- [ ] **Step 1: Write the world file**

Create `/home/ubuntu/git/px4/two_pads.sdf` with exactly this content (it is the stock `default.sdf` with the world renamed to `two_pads` and two cylinder models added after the ground plane):

```xml
<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="two_pads">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>true</shadows>
    </scene>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>1 1</size>
            </plane>
          </geometry>
          <surface>
            <friction>
              <ode/>
            </friction>
            <bounce/>
            <contact/>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>500 500</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
            <specular>0.8 0.8 0.8 1</specular>
          </material>
        </visual>
        <pose>0 0 0 0 -0 0</pose>
        <inertial>
          <pose>0 0 0 0 -0 0</pose>
          <mass>1</mass>
          <inertia>
            <ixx>1</ixx>
            <ixy>0</ixy>
            <ixz>0</ixz>
            <iyy>1</iyy>
            <iyz>0</iyz>
            <izz>1</izz>
          </inertia>
        </inertial>
        <enable_wind>false</enable_wind>
      </link>
      <pose>0 0 0 0 -0 0</pose>
      <self_collide>false</self_collide>
    </model>
    <model name="pad_a">
      <static>true</static>
      <pose>0 0 1 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <cylinder>
              <radius>1.0</radius>
              <length>2.0</length>
            </cylinder>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder>
              <radius>1.0</radius>
              <length>2.0</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>0.1 0.6 0.1 1</ambient>
            <diffuse>0.1 0.6 0.1 1</diffuse>
            <specular>0.1 0.2 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>
    <model name="pad_b">
      <static>true</static>
      <pose>0 10 1 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <cylinder>
              <radius>1.0</radius>
              <length>2.0</length>
            </cylinder>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder>
              <radius>1.0</radius>
              <length>2.0</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>0.7 0.1 0.1 1</ambient>
            <diffuse>0.7 0.1 0.1 1</diffuse>
            <specular>0.2 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>
    <light name="sunUTC" type="directional">
      <pose>0 0 500 0 -0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.001 0.625 -0.78</direction>
      <diffuse>0.904 0.904 0.904 1</diffuse>
      <specular>0.271 0.271 0.271 1</specular>
      <attenuation>
        <range>2000</range>
        <linear>0</linear>
        <constant>1</constant>
        <quadratic>0</quadratic>
      </attenuation>
      <spot>
        <inner_angle>0</inner_angle>
        <outer_angle>0</outer_angle>
        <falloff>0</falloff>
      </spot>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg> 8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
  </world>
</sdf>
```

- [ ] **Step 2: Validate the SDF against the Gazebo schema**

Run (uses the base image's `gz` so the schema matches the runtime):

```bash
docker run --rm -v /home/ubuntu/git/px4/two_pads.sdf:/tmp/two_pads.sdf \
  --entrypoint gz jonasvautherin/px4-gazebo-headless:latest sdf -k /tmp/two_pads.sdf
```

Expected: prints `Valid.` and exits 0. (No schema errors about cylinders or the world.)

- [ ] **Step 3: Confirm the world name matches the filename stem**

Run:

```bash
grep -m1 '<world name=' /home/ubuntu/git/px4/two_pads.sdf
```

Expected: `<world name="two_pads">` (must match `PX4_GZ_WORLD=two_pads`).

- [ ] **Step 4: Commit**

```bash
cd /home/ubuntu/git/px4
git add two_pads.sdf
git commit -m "feat: add two_pads Gazebo world with green/red landing cylinders"
```

---

### Task 2: Create the `pad_flight.py` MAVSDK mission

**Files:**
- Create: `/home/ubuntu/git/px4/pad_flight.py`

- [ ] **Step 1: Write the flight script**

Create `/home/ubuntu/git/px4/pad_flight.py` with exactly this content:

```python
#!/usr/bin/env python3
"""
Pad-to-pad flight with PX4 SITL via MAVSDK.

The x500 quad starts resting on top of cylinder "Pad A", takes off, cruises
PAD_DISTANCE metres North to cylinder "Pad B", and lands on top of it.

Both pads are the same height, so the hop is essentially a constant-altitude
translation. PX4 sets its home / local-NED origin at the drone's spawn point
(Pad A's top), so in this script's NED frame:
  down = 0            -> pad-top height (start and landing height)
  down = -CRUISE_ALT  -> cruise altitude above the pads
The ground plane is PAD_HEIGHT m *below* home.

Frames: cylinder poses in two_pads.sdf are Gazebo ENU (+Y = North); the
waypoints here are PX4 NED (north axis). Pad B at Gazebo (0, PAD_DISTANCE)
=> NED (north=PAD_DISTANCE, east=0).
"""

import asyncio

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

# --- tunables ---------------------------------------------------------------
CONNECTION = "udpin://0.0.0.0:14540"  # PX4 offboard port forwarded by the container
PAD_HEIGHT = 2.0          # cylinder top height (m); for reference / documentation
PAD_DISTANCE = 10.0       # North distance from Pad A to Pad B (m)
CRUISE_ALT = 5.0          # cruise height above the pad tops (m)
APPROACH_CLEARANCE = 1.0  # hover height above Pad B before final land (m)
SETTLE = 8.0              # seconds to dwell at each setpoint
# ----------------------------------------------------------------------------

CRUISE_DOWN = -CRUISE_ALT
APPROACH_DOWN = -APPROACH_CLEARANCE

# NED waypoints (origin = Pad A top): north, east, down, yaw_deg
WAYPOINTS = [
    PositionNedYaw(0.0,          0.0, CRUISE_DOWN,   0.0),  # climb / hold over Pad A
    PositionNedYaw(PAD_DISTANCE, 0.0, CRUISE_DOWN,   0.0),  # cruise North to over Pad B
    PositionNedYaw(PAD_DISTANCE, 0.0, APPROACH_DOWN, 0.0),  # descend over Pad B
]
LABELS = ["hold over Pad A", "cruise to Pad B", "descend over Pad B"]


async def wait_until_connected(drone: System) -> None:
    print("Waiting for vehicle to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("-- Connected to vehicle")
            return


async def wait_until_ready(drone: System) -> None:
    print("Waiting for global position estimate (GPS lock + home set)...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("-- Position OK, ready to fly")
            return


async def run() -> None:
    drone = System()
    await drone.connect(system_address=CONNECTION)

    await wait_until_connected(drone)
    await wait_until_ready(drone)

    print("-- Arming")
    await drone.action.arm()

    print(f"-- Taking off from Pad A to {CRUISE_ALT} m")
    await drone.action.set_takeoff_altitude(CRUISE_ALT)
    await drone.action.takeoff()
    await asyncio.sleep(10)  # let it climb and stabilise

    print("-- Starting Offboard mode")
    await drone.offboard.set_position_ned(WAYPOINTS[0])
    try:
        await drone.offboard.start()
    except OffboardError as error:
        print(f"Offboard start failed: {error._result.result}; disarming")
        await drone.action.disarm()
        return

    for wp, label in zip(WAYPOINTS, LABELS):
        print(f"   {label}: N={wp.north_m:.0f} E={wp.east_m:.0f} alt={-wp.down_m:.1f}")
        await drone.offboard.set_position_ned(wp)
        await asyncio.sleep(SETTLE)

    print("-- Stopping Offboard mode")
    await drone.offboard.stop()

    print("-- Landing on Pad B")
    await drone.action.land()

    # Wait until PX4 reports the vehicle is no longer in air, then finish.
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print("-- Landed on Pad B")
            break

    print("-- Done")


if __name__ == "__main__":
    asyncio.run(run())
```

- [ ] **Step 2: Verify it compiles**

Run:

```bash
cd /home/ubuntu/git/px4 && python3 -m py_compile pad_flight.py && echo COMPILE_OK
```

Expected: prints `COMPILE_OK`, no syntax errors.

- [ ] **Step 3: Verify imports resolve against the project venv (has mavsdk)**

Run:

```bash
cd /home/ubuntu/git/px4 && ./venv/bin/python -c "import ast,sys; ast.parse(open('pad_flight.py').read()); import pad_flight; print('IMPORT_OK')"
```

Expected: prints `IMPORT_OK`. (Importing runs only module-level code — the `if __name__ == '__main__'` guard means it will NOT try to connect.)

- [ ] **Step 4: Commit**

```bash
cd /home/ubuntu/git/px4
git add pad_flight.py
git commit -m "feat: add pad_flight.py MAVSDK pad-to-pad mission"
```

---

### Task 3: Wire the entrypoint to spawn on Pad A and run the new mission

**Files:**
- Modify: `/home/ubuntu/git/px4/run_mission.sh`

- [ ] **Step 1: Replace the file contents**

Overwrite `/home/ubuntu/git/px4/run_mission.sh` with exactly this (changes: `PX4_GZ_MODEL_POSE` export, runs `pad_flight.py`, passes `-w two_pads`):

```bash
#!/usr/bin/env bash
# Container entrypoint: run PX4+Gazebo (two_pads world), stream the 3D GUI to a
# browser, and fly the pad-to-pad mission.
#
# Three things run together:
#   1. PX4 + Gazebo *server* — FOREGROUND via the base image's entrypoint, so it
#      keeps the controlling TTY it needs to start Gazebo (without a TTY it hangs).
#   2. The flight script — BACKGROUND. It only does network I/O and waits for the
#      vehicle to be healthy before arming, so it can't steal the TTY.
#   3. The browser viewer — BACKGROUND: Gazebo GUI -> x11vnc -> noVNC on :8080.
set -u

# Spawn the x500 resting on top of Pad A (cylinder top = 2 m; +0.05 m settle).
# Pose is Gazebo ENU "x,y,z,roll,pitch,yaw"; read by PX4's px4-rc.gzsim.
export PX4_GZ_MODEL_POSE="0,0,2.05,0,0,0"

# ── 1+2 deferred: launch flight in the background ──────────────────────────
(
  echo "[mission] waiting for PX4 to come up, then flying pad-to-pad..."
  python3 -u /mission/pad_flight.py
  echo "[mission] flight finished (rc=$?). Sim stays up; 'docker compose down' to stop."
) &

# ── 3: browser 3D view (Gazebo GUI -> x11vnc -> noVNC) ─────────────────────
(
  export DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
  # The base entrypoint starts Xvfb :99 and (via PX4) the headless gz server.
  for _ in $(seq 1 60);  do [ -e /tmp/.X11-unix/X99 ] && break; sleep 1; done
  for _ in $(seq 1 120); do gz topic -l 2>/dev/null | grep -q . && break; sleep 1; done
  fluxbox                                                  >/tmp/fluxbox.log 2>&1 &
  gz sim -g                                                >/tmp/gzgui.log   2>&1 &
  x11vnc -display :99 -forever -shared -nopw -quiet -rfbport 5900 >/tmp/x11vnc.log 2>&1 &
  websockify --web=/usr/share/novnc 8080 localhost:5900    >/tmp/novnc.log   2>&1 &
  echo "[viewer] 3D view: http://localhost:8080/vnc.html?autoconnect=true&resize=remote"
) &

# ── 1: PX4 + Gazebo server in the FOREGROUND (world=two_pads, IPs=API,QGC) ──
exec /root/entrypoint.sh -w two_pads 127.0.0.1 127.0.0.1
```

- [ ] **Step 2: Verify the script is valid bash**

Run:

```bash
bash -n /home/ubuntu/git/px4/run_mission.sh && echo BASH_OK
```

Expected: prints `BASH_OK`, no syntax errors.

- [ ] **Step 3: Verify the three intended changes are present**

Run:

```bash
cd /home/ubuntu/git/px4
grep -q 'PX4_GZ_MODEL_POSE="0,0,2.05,0,0,0"' run_mission.sh \
  && grep -q 'pad_flight.py' run_mission.sh \
  && grep -q '/root/entrypoint.sh -w two_pads 127.0.0.1 127.0.0.1' run_mission.sh \
  && echo WIRING_OK
```

Expected: prints `WIRING_OK`.

- [ ] **Step 4: Commit**

```bash
cd /home/ubuntu/git/px4
git add run_mission.sh
git commit -m "feat: spawn on Pad A and run pad_flight in two_pads world"
```

---

### Task 4: Bake the world + script into the image

**Files:**
- Modify: `/home/ubuntu/git/px4/Dockerfile`

- [ ] **Step 1: Update the COPY lines**

In `/home/ubuntu/git/px4/Dockerfile`, replace this line:

```dockerfile
COPY square_flight.py healthcheck.py run_mission.sh ./
```

with these two lines:

```dockerfile
COPY square_flight.py pad_flight.py healthcheck.py run_mission.sh ./
COPY two_pads.sdf /root/px4/Tools/simulation/gz/worlds/two_pads.sdf
```

- [ ] **Step 2: Verify both edits are present**

Run:

```bash
cd /home/ubuntu/git/px4
grep -q 'COPY square_flight.py pad_flight.py healthcheck.py run_mission.sh ./' Dockerfile \
  && grep -q 'COPY two_pads.sdf /root/px4/Tools/simulation/gz/worlds/two_pads.sdf' Dockerfile \
  && echo DOCKERFILE_OK
```

Expected: prints `DOCKERFILE_OK`.

- [ ] **Step 3: Commit**

```bash
cd /home/ubuntu/git/px4
git add Dockerfile
git commit -m "build: copy two_pads world and pad_flight into the image"
```

---

### Task 5: Update the README

**Files:**
- Modify: `/home/ubuntu/git/px4/README.md`

- [ ] **Step 1: Replace the title + intro (lines 1–23)**

In `/home/ubuntu/git/px4/README.md`, replace the section from the top of the file through the first `> First up takes a few minutes...` blockquote with:

```markdown
# PX4 SITL + MAVSDK pad-to-pad flight demo (with browser 3D view)

## Quick start — one command, watch it in your browser

```bash
docker compose up -d --build
```

Then open this in your browser and watch the drone fly:

```
http://localhost:8080/vnc.html?autoconnect=true&resize=remote
```

That's it. The container starts PX4 + Gazebo with two cylinder landing pads,
streams the 3D world to your browser over noVNC, and automatically flies the
x500 quad: it **starts on top of the green pad → takes off → cruises 10 m North
→ lands on top of the red pad**. Follow the flight log with
`docker compose logs -f` (watch for `-- Landed on Pad B` / `-- Done`). Stop
everything with `docker compose down`.

> First `up` takes a few minutes (it builds the image, then Gazebo initialises
> ~30–60 s before the flight begins). The 3D view is software-rendered, so it's
> smooth-ish, not GPU-fast — fine for watching.
```

- [ ] **Step 2: Update the File table rows**

In the `## What's in the box` table, replace the `square_flight.py` row with these rows:

```markdown
| `two_pads.sdf`      | Gazebo world: two static cylinders (green Pad A, red Pad B) 10 m apart. Baked into the image's worlds dir. |
| `pad_flight.py`     | MAVSDK script: connect → arm → take off from Pad A → cruise North → land on Pad B. The active mission. |
| `square_flight.py`  | The original square-flight mission, kept for reference (not run by default). |
```

- [ ] **Step 3: Replace the Tunables table**

Replace the `## Tunables` table body (the `CONNECTION`/`TAKEOFF_ALT`/`SIDE`/`SETTLE` rows) with:

```markdown
| `CONNECTION`         | MAVSDK connection URL                     | `udpin://0.0.0.0:14540` |
| `PAD_HEIGHT`         | Cylinder top height (m), for reference    | `2.0`   |
| `PAD_DISTANCE`       | North distance from Pad A to Pad B (m)    | `10.0`  |
| `CRUISE_ALT`         | Cruise height above the pad tops (m)      | `5.0`   |
| `APPROACH_CLEARANCE` | Hover height above Pad B before `land()`  | `1.0`   |
| `SETTLE`             | Seconds to dwell at each setpoint         | `8.0`   |
```

- [ ] **Step 4: Update the "How it works" spawn note**

Add a 4th item to the `## How it works` numbered list:

```markdown
4. **Spawn on a pad.** `PX4_GZ_MODEL_POSE="0,0,2.05,0,0,0"` (Gazebo ENU) places
   the x500 on top of Pad A (2 m cylinder + 5 cm settle). The world is selected
   with `-w two_pads`; its `<world name>` matches the filename so PX4's
   `/world/two_pads/...` services resolve.
```

- [ ] **Step 5: Update the expected flight log block**

Replace the expected-log code block under `## Flight details` with:

```markdown
  ```
  -- Connected to vehicle
  -- Position OK, ready to fly
  -- Arming
  -- Taking off from Pad A to 5.0 m
  -- Starting Offboard mode
     hold over Pad A / cruise to Pad B / descend over Pad B
  -- Landing on Pad B
  -- Landed on Pad B
  -- Done
  ```
```

- [ ] **Step 6: Verify the README mentions the new flow and not stale square-only wording**

Run:

```bash
cd /home/ubuntu/git/px4
grep -q 'pad-to-pad' README.md && grep -q 'Landed on Pad B' README.md \
  && grep -q 'two_pads.sdf' README.md && echo README_OK
```

Expected: prints `README_OK`.

- [ ] **Step 7: Commit**

```bash
cd /home/ubuntu/git/px4
git add README.md
git commit -m "docs: describe the pad-to-pad flight in the README"
```

---

### Task 6: Integration run — build, fly, and verify in the sim

This is the acceptance test. It actually runs the simulator and checks the flight.

**Files:** none (runs the stack).

- [ ] **Step 1: Build and start the stack**

Run:

```bash
cd /home/ubuntu/git/px4 && docker compose up -d --build
```

Expected: builds the image and starts container `px4-mission` (exit 0).

- [ ] **Step 2: Confirm the world loaded and the drone spawned on Pad A (no fall-through)**

Wait ~60–90 s, then run:

```bash
cd /home/ubuntu/git/px4 && docker compose logs 2>&1 | grep -E "world: |two_pads|Gazebo world is ready|ERROR.*Timed out"
```

Expected: a line `Starting gazebo with world: .../two_pads.sdf` and `Gazebo world is ready`; NO `Timed out waiting for Gazebo world`. (A timeout here means the `<world name>` ≠ filename — fix Task 1 Step 3.)

- [ ] **Step 3: Watch the flight to completion**

Run (streams up to ~3 min, stops when the flight reports done):

```bash
cd /home/ubuntu/git/px4 && timeout 220 docker compose logs -f 2>&1 \
  | grep --line-buffered -E "Taking off from Pad A|cruise to Pad B|Landing on Pad B|Landed on Pad B|-- Done|Offboard start failed"
```

Expected, in order:
```
-- Taking off from Pad A to 5.0 m
   cruise to Pad B: ...
-- Landing on Pad B
-- Landed on Pad B
-- Done
```

- [ ] **Step 4: Verify the elevated landing actually settled on the pad (risk mitigation)**

If Step 3 shows `-- Landing on Pad B` but never `-- Landed on Pad B` within the timeout, PX4's land-detector did not fire on the elevated pad. Apply the mitigation from the spec: lower the approach so the drone is nearly touching before `land()` takes over. Edit `/home/ubuntu/git/px4/pad_flight.py`:

```python
APPROACH_CLEARANCE = 0.2  # hover height above Pad B before final land (m)
```

Then rebuild and re-run Steps 1+3:

```bash
cd /home/ubuntu/git/px4 && docker compose up -d --build
```

Expected after the change: `-- Landed on Pad B` appears, then `-- Done`. Commit the tune if it was needed:

```bash
cd /home/ubuntu/git/px4 && git add pad_flight.py \
  && git commit -m "fix: lower approach clearance so land-detector fires on the pad"
```

- [ ] **Step 5: (Optional, visual) Confirm the 3D view**

Open `http://localhost:8080/vnc.html?autoconnect=true&resize=remote` in a browser and confirm: two cylinders (green + red), the quad starting on the green one and ending on the red one. (Software-rendered, so allow it to be slow.)

- [ ] **Step 6: Tear down**

Run:

```bash
cd /home/ubuntu/git/px4 && docker compose down
```

Expected: container stopped and removed.

---

## Self-Review notes

- **Spec coverage:** world file w/ two cylinders (Task 1) ✓; spawn-on-Pad-A via `PX4_GZ_MODEL_POSE` (Task 3) ✓; `pad_flight.py` takeoff→cruise→descend→land (Task 2) ✓; Dockerfile copy + `-w two_pads` (Tasks 3–4) ✓; README (Task 5) ✓; elevated-landing risk + mitigation (Task 6 Step 4) ✓; `square_flight.py` kept (no task deletes it) ✓.
- **Frame consistency:** Pad B Gazebo `(0,10)` = NED `(north=10,east=0)`; flight waypoints use `PAD_DISTANCE` on the north axis ✓.
- **Name consistency:** `two_pads` used identically for filename, `<world name>`, `-w` flag, and `PX4_GZ_WORLD` topic namespace ✓. `APPROACH_CLEARANCE`/`CRUISE_ALT`/`PAD_DISTANCE` names match between `pad_flight.py` and the README table ✓.
- **No placeholders:** every code/edit step has full content and a concrete verification command ✓.
```
