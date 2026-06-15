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
