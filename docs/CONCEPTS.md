# What is all this? (A plain-English guide)

New to drones, simulators, and PX4? Start here. This page explains the four
tools this project uses — **MAVLink**, **PX4**, **gz sim (Gazebo)**, and
**x11vnc** — with no prior knowledge assumed. Read it once and the rest of the
repo will make sense.

---

## The 30-second big picture

This project flies a **pretend drone** on your computer and lets you **watch it
in a web browser**. Nothing physical happens — there is no real drone, no
propellers, no GPS. Everything is software pretending to be a real flight.

To pull that off, four jobs need doing, and each tool does one of them:

| The job | The tool | Real-world analogy |
| ------- | -------- | ------------------ |
| Be the drone's "brain" (decide how to fly) | **PX4** | The autopilot / pilot |
| Be the fake world with gravity, ground, wind | **gz sim (Gazebo)** | A video-game physics world |
| Let the brain and our flight script talk | **MAVLink** | The radio language they speak |
| Show the 3D world on your screen / browser | **x11vnc** | Screen-sharing software |

Here's how they connect:

```
   our flight script  ──MAVLink──►  PX4  ──►  gz sim (the fake world)
   (pad_flight.py)                (brain)        │
                                                 │ renders a 3D picture
                                                 ▼
                                  x11vnc ──► your web browser
```

The script tells PX4 "take off, fly there, land." PX4 figures out the motor
commands and sends them into the simulated world (gz sim), which calculates
where the drone actually moves. x11vnc copies the 3D picture out to your browser
so you can watch.

---

## PX4 — the drone's brain (the autopilot)

**PX4 is the software that actually flies a drone.** On a real drone it runs on a
small computer board bolted to the frame (a "flight controller"). It reads the
sensors (GPS, compass, gyroscope), decides how fast each motor should spin to
keep the drone stable, and carries out commands like "take off" or "land."

A real pilot says *where* to go; PX4 handles the thousands of tiny corrections
per second needed to *stay in the air* and get there.

In this project we don't have a real drone, so we run PX4 in a mode called
**SITL — "Software In The Loop."** That just means: PX4, the exact same flight
brain, runs as a normal program on your PC instead of on a drone's circuit
board. It thinks it's flying a real drone; really it's flying a simulated one.

> **Take away:** PX4 = the autopilot. SITL = running that autopilot as plain
> software on your computer, with no real hardware.

---

## gz sim (Gazebo) — the pretend world

PX4 needs *something* to fly. **Gazebo is a physics simulator: a fake 3D world
with gravity, ground, objects, and simulated sensors.** (`gz sim` is the command
that runs it; "Gazebo" and "gz" are the same thing — it used to be called
"Ignition Gazebo.")

Think of it as a very accurate video game whose only player is the drone.
Gazebo provides:
- the **ground**, the **two cylinder pads** in this demo, and the air;
- **gravity and physics**, so a drone that loses power actually falls;
- **fake sensors** (GPS, camera, etc.) that feed realistic data back to PX4.

Gazebo runs in two halves:
- a **server** — does the physics math (this is the part PX4 talks to). It can
  run with no screen at all ("headless").
- a **GUI** (`gz sim -g`) — the optional 3D window a human looks at. It just
  *draws a picture* of what the server is simulating.

In this project the server and PX4 run automatically; the GUI is what gets
streamed to your browser so you can watch.

> **Take away:** Gazebo = the simulated world and its physics. The "server" does
> the simulation; the "GUI" just shows it on screen.

---

## MAVLink — the language drones speak

PX4 (the brain) and our flight script (`pad_flight.py`) are two separate
programs. They need a common language to exchange messages like "what's your
altitude?" or "arm the motors and take off." **That language is MAVLink** — a
compact messaging format designed for drones and ground stations.

If you've seen apps like **QGroundControl** showing a drone on a map, that app
is "speaking MAVLink" to the drone over a radio link. Same idea here, except the
messages travel over the local network inside your computer instead of over a
radio.

A few names you'll see that are built *on top of* MAVLink:
- **MAVSDK** — a friendly toolkit that lets us write the flight in Python
  (`drone.action.takeoff()`) instead of hand-assembling raw MAVLink messages.
  Our `pad_flight.py` uses MAVSDK.
- **`mavsdk_server`** — a small helper MAVSDK starts behind the scenes; it
  translates our Python calls into actual MAVLink messages for PX4.

> **Take away:** MAVLink = the messaging language between the flight software and
> the drone. MAVSDK = the easy Python way to send those messages.

---

## x11vnc — letting you watch in a browser

The Gazebo 3D window normally appears on a monitor. But this whole thing runs
inside a **Docker container** (a sealed, headless box with no monitor attached).
So how do you *see* the drone fly? That's x11vnc's job.

To understand it, three quick pieces:

1. **X / "the display"** — on Linux, programs draw their windows onto a "display"
   managed by an X server. Normally that display is your physical monitor.
2. **Xvfb ("X virtual framebuffer")** — a fake, invisible display. The Gazebo GUI
   draws into it even though no monitor exists. (Think: a screen that lives only
   in memory.)
3. **x11vnc** — software that takes whatever is on a display (here, the invisible
   Xvfb one) and **shares it over the network**, like a remote-desktop tool.

Two more helpers finish the chain so it works in a *browser* (no app to install):
- **noVNC** — a VNC viewer that runs inside a web page.
- **websockify** — a bridge that lets the browser's noVNC talk to x11vnc.

Put together: `Gazebo GUI → draws on Xvfb → x11vnc shares it → websockify/noVNC →
your browser at http://localhost:8080`.

> **Take away:** x11vnc = screen-sharing for the simulator's window, so you can
> watch the 3D view in a browser even though it's running in a headless box.

---

## Putting it together: what happens when you run this demo

1. You run `docker compose up`. The container starts **PX4** and the **Gazebo**
   server (the brain + the world).
2. PX4 spawns the simulated drone sitting on **Pad A** (the green cylinder).
3. Our **`pad_flight.py`** script connects to PX4 over **MAVLink** (via MAVSDK)
   and commands: arm → take off → fly to **Pad B** (the red cylinder) → land.
4. Gazebo simulates the physics of every moment of that flight.
5. The Gazebo **GUI** draws the 3D picture onto the invisible **Xvfb** display;
   **x11vnc** + noVNC stream it to your **browser** so you can watch.

That's the entire system. Four tools, four jobs, one little drone hopping from
one cylinder to another.

---

## Mini-glossary

| Term | Meaning |
| ---- | ------- |
| **PX4** | The drone autopilot software (the "brain"). |
| **SITL** | "Software In The Loop" — running PX4 as plain software, no hardware. |
| **Gazebo / gz sim** | The 3D physics simulator (the fake world). |
| **headless** | Running with no screen/monitor attached. |
| **MAVLink** | The messaging language drones and ground stations speak. |
| **MAVSDK** | A toolkit to send MAVLink commands easily (we use it from Python). |
| **mavsdk_server** | Helper that turns MAVSDK calls into MAVLink for PX4. |
| **QGroundControl** | A popular app that talks MAVLink to show/control a drone. |
| **X / display** | The Linux system that draws program windows. |
| **Xvfb** | A virtual (invisible, in-memory) display. |
| **x11vnc** | Shares a display over the network (remote-desktop style). |
| **noVNC / websockify** | Let you view that shared screen inside a web browser. |
| **Docker container** | A sealed, portable box that runs all of the above together. |
| **NED** | "North-East-Down" — the coordinate system the flight path uses. |
| **arm** | Enable the motors (a safety step before any flight). |
