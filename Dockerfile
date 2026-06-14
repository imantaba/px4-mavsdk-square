# PX4 SITL + Gazebo (headless server) + a browser-viewable 3D GUI + the MAVSDK
# square-flight mission — all in one image. `docker compose up -d` starts the
# simulator, streams the Gazebo 3D world to a browser (noVNC on :8080), and
# flies the square automatically.
FROM jonasvautherin/px4-gazebo-headless:latest

# MAVSDK (Python) — the pip wheel bundles the mavsdk_server binary too.
# Base is Ubuntu 24.04, so PEP 668 requires --break-system-packages.
RUN pip3 install --no-cache-dir --break-system-packages mavsdk

# Browser 3D viewer stack:
#   gz sim -g (GUI, software-rendered on the base image's Xvfb :99)
#   -> x11vnc (exports :99 over VNC) -> websockify/noVNC (serves it on :8080)
# fluxbox is a tiny WM so the Gazebo window maximises sanely.
RUN apt-get update && apt-get install -y --no-install-recommends \
        x11vnc websockify novnc fluxbox \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /mission
COPY square_flight.py pad_flight.py healthcheck.py run_mission.sh ./
COPY two_pads.sdf /root/px4/Tools/simulation/gz/worlds/two_pads.sdf
RUN chmod +x run_mission.sh

EXPOSE 8080
ENTRYPOINT ["/mission/run_mission.sh"]
