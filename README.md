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

---

## What's in the box

Everything runs in a **single container** built from
`jonasvautherin/px4-gazebo-headless`:

```
            docker compose up -d --build
                        │
                        ▼
        ┌───────────────────────────────┐
        │        px4-mission             │
        │                                │
        │  PX4 SITL + Gazebo server      │  (foreground — keeps the TTY)
        │            │                   │
        │            ▼                   │
        │  gz sim -g  (3D GUI on :99)    │
        │            │                   │
        │            ▼                   │
        │  x11vnc ──► websockify/noVNC   │  ──► port 8080
        │                                │
        │  pad_flight.py (MAVSDK)        │  (background — arms & flies)
        └───────────────────────────────┘
                        │
                        ▼
        browser → http://localhost:8080/vnc.html
```

| File                | Role |
| ------------------- | ---- |
| `docker-compose.yml`| One-command orchestration: `build: .`, publishes port `8080`, `tty: true`. |
| `Dockerfile`        | `FROM jonasvautherin/px4-gazebo-headless`; adds `mavsdk`, `x11vnc`, `websockify`, `novnc`, `fluxbox`; copies the code in. |
| `run_mission.sh`    | Container entrypoint — runs the Gazebo server (foreground), the GUI/VNC/noVNC viewer, and the flight script together. |
| `two_pads.sdf`      | Gazebo world: two static cylinders (green Pad A, red Pad B) 10 m apart. Baked into the image's worlds dir. |
| `pad_flight.py`     | MAVSDK script: connect → arm → take off from Pad A → cruise North → land on Pad B. The active mission. |
| `square_flight.py`  | The original square-flight mission, kept for reference (not run by default). |
| `healthcheck.py`    | Quick probe: connect and print health flags (look for `armable=True`) without flying. |

## Tunables (top of `pad_flight.py`)

| Name                 | Meaning                                   | Default |
| -------------------- | ----------------------------------------- | ------- |
| `CONNECTION`         | MAVSDK connection URL                     | `udpin://0.0.0.0:14540` |
| `PAD_HEIGHT`         | Cylinder top height (m), for reference    | `2.0`   |
| `PAD_DISTANCE`       | North distance from Pad A to Pad B (m)    | `10.0`  |
| `CRUISE_ALT`         | Cruise height above the pad tops (m)      | `5.0`   |
| `APPROACH_CLEARANCE` | Hover height above Pad B before `land()`  | `1.0`   |
| `SETTLE`             | Seconds to dwell at each setpoint         | `8.0`   |

Edit, then `docker compose up -d --build` again to re-fly with new values.

## How it works (the three things that bit us)

1. **TTY is mandatory.** The base image runs `px4` in the foreground and needs a
   controlling TTY, or Gazebo never attaches — no sensors, no EKF, and it hangs
   forever. Hence `tty: true` in compose, and the flight script runs in the
   *background* so it can't steal the TTY (`run_mission.sh` `exec`s PX4 in front).
2. **MAVLink target IP.** The base entrypoint takes `[HOST_API] [HOST_QGC]`. We
   pass `127.0.0.1 127.0.0.1`; without it the image uses a stale baked-in default
   (`172.24.48.129`) and streams telemetry to an address that doesn't exist, so
   MAVSDK never connects. Everything is in one container now, so loopback is correct.
3. **Software GL.** The Gazebo GUI renders with `LIBGL_ALWAYS_SOFTWARE=1`
   (llvmpipe), since there's no GPU in the container.
4. **Spawn on a pad.** `PX4_GZ_MODEL_POSE="0,0,2.05,0,0,0"` (Gazebo ENU) places
   the x500 on top of Pad A (2 m cylinder + 5 cm settle). The world is selected
   with `-w two_pads`; its `<world name>` matches the filename so PX4's
   `/world/two_pads/...` services resolve.

## Flight details

- The hop is flown in the local **NED** frame, so `(0,0)` is the takeoff point on
  Pad A — `down = 0` is the (equal) pad-top height, and Pad B (10 m North) is
  reached at `north = 10`. It doesn't depend on the simulated GPS coordinates.
- Expected flight log:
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

## Run without the browser view (headless / scripted)

If you just want the flight and no 3D GUI, run the base image directly and drive
it with the script from a venv:

```bash
docker run -d -t --name px4sitl --network host \
  jonasvautherin/px4-gazebo-headless:latest 127.0.0.1
python3 -m venv venv && ./venv/bin/pip install mavsdk
./venv/bin/python square_flight.py
```

(`--network host` keeps MAVLink on loopback, which also sidesteps any system-wide
TUN/VPN proxy — loopback never enters the tunnel.)

## Watch in QGroundControl instead of the browser

Run the headless container above with `--network host`; PX4 streams the GCS link
to `127.0.0.1:14550`, so a QGroundControl on the same host auto-connects and
shows the vehicle on a map with its flight trail.

## Troubleshooting

- **Browser shows nothing / can't connect:** give it ~60 s after `up` (Gazebo +
  noVNC need to start). Check `docker compose logs` for the `[viewer]` line, and
  that port 8080 is published (`docker compose ps`).
- **The drone does one extra hop ~1 min after landing:** harmless. Once the
  mission script exits, MAVSDK's auto-spawned `mavsdk_server` lingers briefly and
  flushes buffered commands to PX4 during teardown, which triggers a single
  spurious arm/takeoff/land. It happens once, then stops; the pad-to-pad mission
  itself (`-- Landed on Pad B` / `-- Done`) is already complete. `docker compose
  down` ends everything.
- **MAVSDK can't connect:** verify PX4 packets reach the listener:
  ```bash
  python3 -c "import socket;s=socket.socket(2,2);s.bind(('0.0.0.0',14540));s.settimeout(8);print(s.recvfrom(2048)[1])"
  ```
  A `('127.0.0.1', 145xx)` source means PX4 is talking (good); a timeout means
  the target IP / TTY setup is wrong (see *How it works*).
- **`healthcheck.py` output looks empty when piped:** it's buffered — run with
  `python -u` if you pipe through `tail`/`timeout`.
- Older `mavsdk` releases want `udp://:14540` instead of `udpin://0.0.0.0:14540`.
