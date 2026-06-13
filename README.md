# PX4 SITL + MAVSDK square-flight demo (with browser 3D view)

## Quick start — one command, watch it in your browser

```bash
docker compose up -d --build
```

Then open this in your browser and watch the drone fly:

```
http://localhost:8080/vnc.html?autoconnect=true&resize=remote
```

That's it. The container starts PX4 + Gazebo, streams the 3D world to your
browser over noVNC, and automatically flies the x500 quad: **take off → 10 m
square → land**. Follow the flight log with `docker compose logs -f` (watch for
`-- Landed` / `-- Done`). Stop everything with `docker compose down`.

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
        │  square_flight.py (MAVSDK)     │  (background — arms & flies)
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
| `square_flight.py`  | MAVSDK script: connect → arm → take off → fly a 10 m square (Offboard/NED) → land. |
| `healthcheck.py`    | Quick probe: connect and print health flags (look for `armable=True`) without flying. |

## Tunables (top of `square_flight.py`)

| Name          | Meaning                          | Default |
| ------------- | -------------------------------- | ------- |
| `CONNECTION`  | MAVSDK connection URL            | `udpin://0.0.0.0:14540` |
| `TAKEOFF_ALT` | Hover altitude (m)               | `5.0`   |
| `SIDE`        | Square side length (m)           | `10.0`  |
| `SETTLE`      | Seconds to dwell at each corner  | `8.0`   |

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

## Flight details

- The square is flown in the local **NED** frame, so `(0,0)` is the takeoff
  point — it doesn't depend on the simulated GPS coordinates.
- Expected flight log:
  ```
  -- Connected to vehicle
  -- Position OK, ready to fly
  -- Arming
  -- Taking off to 5.0 m
  -- Flying the square   (corner 0 … corner 4)
  -- Landing
  -- Landed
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
- **MAVSDK can't connect:** verify PX4 packets reach the listener:
  ```bash
  python3 -c "import socket;s=socket.socket(2,2);s.bind(('0.0.0.0',14540));s.settimeout(8);print(s.recvfrom(2048)[1])"
  ```
  A `('127.0.0.1', 145xx)` source means PX4 is talking (good); a timeout means
  the target IP / TTY setup is wrong (see *How it works*).
- **`healthcheck.py` output looks empty when piped:** it's buffered — run with
  `python -u` if you pipe through `tail`/`timeout`.
- Older `mavsdk` releases want `udp://:14540` instead of `udpin://0.0.0.0:14540`.
