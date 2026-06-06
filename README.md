# PX4 SITL + MAVSDK square-flight demo

Spin up a simulated PX4 drone in Docker (PX4 SITL + Gazebo, headless) and fly it
through a square with a small MAVSDK Python script.

## Components

- **Docker image**: `jonasvautherin/px4-gazebo-headless` — PX4 SITL + Gazebo with
  no GUI, and it auto-forwards the MAVLink UDP endpoints to the host so MAVSDK can
  connect from outside the container.
- **`square_flight.py`**: MAVSDK script — connect → arm → take off → fly a 10 m
  square (Offboard / NED setpoints) → land.
- **`venv/`**: local virtualenv with `mavsdk` installed.

## 1. Start the simulator

```bash
docker run --rm -it --network host jonasvautherin/px4-gazebo-headless:latest 127.0.0.1
```

Two arguments matter — both cost us a debugging session, so don't drop them:

- **`127.0.0.1` (the trailing arg)** — the host IP PX4 should send its MAVLink to.
  Without it the image uses a stale baked-in default (`172.24.48.129`), so PX4
  happily streams telemetry to an address that doesn't exist here and MAVSDK
  never connects. With `--network host`, the correct target is loopback.
- **`-it` (or at least `-t`)** — a TTY must be allocated. Run detached without it
  (`docker run -d` alone) and Gazebo never attaches to PX4: no sensors, no EKF,
  and it hangs forever without ever reaching "Ready for takeoff".

`--network host` keeps all MAVLink on loopback, which also sidesteps any
system-wide TUN/VPN proxy (e.g. Throne) — loopback traffic never enters the
tunnel. See Notes.

Leave it running in one terminal; run the script from another. The first start
takes ~30-60 s while Gazebo initialises.

To run it detached instead (handy for scripted/headless use):

```bash
docker run -d -t --name px4sitl --network host \
  jonasvautherin/px4-gazebo-headless:latest 127.0.0.1
# confirm it's healthy:
docker logs px4sitl 2>&1 | grep -E "Takeoff|home|Gazebo world is ready"
```

## 2. Fly the square

```bash
cd ~/git/px4
./venv/bin/python square_flight.py
```

Expected output:

```
Waiting for vehicle to connect...
-- Connected to vehicle
-- Position OK, ready to fly
-- Arming
-- Taking off to 5.0 m
-- Starting Offboard mode
-- Flying the square
   corner 0 ... corner 4
-- Landing
-- Landed
-- Done
```

## Tunables (top of `square_flight.py`)

| Name          | Meaning                                   | Default |
| ------------- | ----------------------------------------- | ------- |
| `CONNECTION`  | MAVSDK connection URL                     | `udpin://0.0.0.0:14540` |
| `TAKEOFF_ALT` | Hover altitude (m)                        | `5.0`   |
| `SIDE`        | Square side length (m)                    | `10.0`  |
| `SETTLE`      | Seconds to dwell at each corner           | `8.0`   |

## Notes

- The square is flown in the local **NED** frame, so `(0,0)` is the takeoff point —
  it doesn't depend on the simulated GPS coordinates.
- If MAVSDK can't connect, first verify PX4 packets actually reach the host:
  ```bash
  python3 -c "import socket;s=socket.socket(2,2);s.bind(('0.0.0.0',14540));s.settimeout(8);print(s.recvfrom(2048)[1])"
  ```
  A `('127.0.0.1', 145xx)` source means PX4 is talking to you (good); a timeout
  means the target IP / `--network host` / `-t` setup is wrong (see step 1).
- Older `mavsdk` releases want `udp://:14540` instead of `udpin://0.0.0.0:14540`.
- **System-wide proxy in TUN mode (Throne, etc.):** harmless for this setup
  because everything is on `127.0.0.1` and loopback never traverses the tunnel.
  It *would* break a docker-bridge approach that sends MAVLink to a routable
  private IP — the proxy can swallow that UDP. Stay on host-net + loopback.
- `healthcheck.py` is a quick probe: connect and print health flags (look for
  `armable=True`) without flying. Output is buffered, so run it with
  `python -u` if you pipe it through `tail`/`timeout`.
