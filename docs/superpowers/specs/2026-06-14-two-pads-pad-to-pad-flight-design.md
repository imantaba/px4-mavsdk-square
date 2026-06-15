# Two-pad pad-to-pad flight — design

## Goal

Extend the PX4 SITL + Gazebo + MAVSDK demo so that, instead of flying a square,
the x500 quad performs a **pad-to-pad hop**: it starts resting on top of one
cylinder ("Pad A"), takes off, cruises to a second cylinder ("Pad B") 10 m away,
and lands on top of it. The flight is viewable in the browser via the existing
noVNC 3D view.

## Scenario & coordinate setup

Two static cylinders, both standing on the ground so their tops are level:

| Pad   | Gazebo pose (ENU) | Radius | Height | Top height | Colour |
| ----- | ----------------- | ------ | ------ | ---------- | ------ |
| Pad A | `(0, 0)`          | 1.0 m  | 2.0 m  | 2.0 m      | green  |
| Pad B | `(0, 10)`         | 1.0 m  | 2.0 m  | 2.0 m      | red    |

Pad B is 10 m due **North** of Pad A (Gazebo `+Y` = North, because the world uses
ENU `world_frame_orientation` aligned to the spherical coordinates).

The drone spawns resting on Pad A via `PX4_GZ_MODEL_POSE="0,0,2.05,0,0,0"` (a
2.05 m spawn height = pad top + ~5 cm settle clearance). PX4 sets its home /
local-NED origin at the drone's spawn point, so in the flight script's NED frame:

- `down = 0`  ≈ pad-top height (where the drone starts and where it will land)
- Pad B's top is also at `down ≈ 0` (equal-height pads → constant-altitude hop)
- the ground plane is ~2 m *below* home (`down ≈ +2`)

This "spawn on a platform" pattern mirrors PX4's own `moving_platform` world,
which spawns a vehicle on a 2.2 m platform with `PX4_GZ_MODEL_POSE=0,0,2.2`.

## Components

### 1. `two_pads.sdf` — custom Gazebo world

A copy of the stock `default.sdf` (physics, ground plane, sun light, scene,
spherical coordinates) with **two cylinder models added**:

```xml
<model name="pad_a">
  <static>true</static>
  <pose>0 0 1 0 0 0</pose>            <!-- centre at z=1 → spans ground..2 m -->
  <link name="link">
    <collision name="collision">
      <geometry><cylinder><radius>1</radius><length>2</length></cylinder></geometry>
    </collision>
    <visual name="visual">
      <geometry><cylinder><radius>1</radius><length>2</length></cylinder></geometry>
      <material><ambient>0.1 0.6 0.1 1</ambient><diffuse>0.1 0.6 0.1 1</diffuse></material>
    </visual>
  </link>
</model>
<!-- pad_b identical but pose "0 10 1 0 0 0" and red material -->
```

The world must be **baked into the image** (not spawned at runtime) because the
drone has to be resting on Pad A the instant PX4 spawns it; a runtime `gz`
service spawn would race the drone spawn and the drone would fall.

### 2. `pad_flight.py` — MAVSDK mission

Same connect → wait-for-health → arm pattern as `square_flight.py`, then:

1. `set_takeoff_altitude(CRUISE_ALT)` + `takeoff()` → climb to ~5 m above the
   pads (NED `down = -CRUISE_ALT`).
2. Start Offboard; hold over Pad A at cruise altitude.
3. Translate North to over Pad B: `PositionNedYaw(PAD_DISTANCE, 0, -CRUISE_ALT, 0)`.
4. Descend over Pad B to ~1 m above its top: `down = -(APPROACH_CLEARANCE)`.
5. Stop Offboard, `action.land()` for the final settle onto Pad B's top,
   wait for `in_air == False`, disarm.

Tunables at the top of the file:

| Name                | Meaning                                   | Default |
| ------------------- | ----------------------------------------- | ------- |
| `CONNECTION`        | MAVSDK connection URL                     | `udpin://0.0.0.0:14540` |
| `PAD_HEIGHT`        | Cylinder top height (m), for reference    | `2.0`   |
| `PAD_DISTANCE`      | North distance from Pad A to Pad B (m)    | `10.0`  |
| `CRUISE_ALT`        | Cruise height above the pad tops (m)      | `5.0`   |
| `APPROACH_CLEARANCE`| Hover height above Pad B before `land()`  | `1.0`   |
| `SETTLE`            | Seconds to dwell at each setpoint         | `8.0`   |

`square_flight.py` is **kept in the repo** for reference; the active mission
becomes `pad_flight.py`.

### 3. Wiring

- **Dockerfile**: `COPY two_pads.sdf` into
  `/root/px4/Tools/simulation/gz/worlds/two_pads.sdf`; also copy `pad_flight.py`.
- **run_mission.sh**:
  - `export PX4_GZ_MODEL_POSE="0,0,2.05,0,0,0"` before launching PX4.
  - Run `pad_flight.py` (background) instead of `square_flight.py`.
  - `exec /root/entrypoint.sh -w two_pads 127.0.0.1 127.0.0.1` (select the world).
- **README**: update narrative + diagram + tunables table for the pad-to-pad hop.

## Data / control flow

```
PX4_GZ_MODEL_POSE (drone on Pad A) ─┐
two_pads.sdf  (-w two_pads) ────────┴─► Gazebo world: Pad A, Pad B, drone on A
                                               │ MAVLink UDP 14540
                                               ▼
                                        pad_flight.py (MAVSDK)
                                        arm → takeoff → cruise N → descend → land on Pad B
```

## Known risks & mitigations

- **Elevated-platform landing:** `action.land()` relies on PX4's land-detector
  firing when the drone contacts Pad B's top rather than the ground. This is the
  same mechanism PX4's `moving_platform` demo uses, so it is expected to work.
  **Mitigation if it doesn't:** lower `APPROACH_CLEARANCE` and descend further in
  Offboard (to ~0.2 m above the pad) before handing off to `land()`. Verified by
  actually running the sim and watching the 3D view + flight log.
- **Frame mix-up (ENU vs NED):** the cylinder poses are authored in Gazebo ENU
  (`+Y` = North) and the flight waypoints in PX4 NED (`north` axis). Pad B at
  Gazebo `(0, 10)` ⇒ NED `(north=10, east=0)`. Documented inline in both files.

## Out of scope

- Moving pads, more than two pads, precision-landing fiducials, or wind.
- GPU rendering (the view stays software-rendered, as today).

## Files changed

- `two_pads.sdf` (new)
- `pad_flight.py` (new)
- `Dockerfile` (copy world + new script)
- `run_mission.sh` (model pose, world flag, run new script)
- `README.md` (update narrative)
- `square_flight.py` (unchanged, kept for reference)
