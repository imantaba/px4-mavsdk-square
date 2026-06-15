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
from mavsdk.action import ActionError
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
    # Wait for position AND is_armable: PX4 only flips is_armable once every
    # preflight check passes (heading/EKF yaw converged, GCS heartbeat seen).
    # Arming before that returns COMMAND_DENIED, so we must not race it.
    print("Waiting for global position + arm-readiness (preflight checks)...")
    async for health in drone.telemetry.health():
        if (health.is_global_position_ok
                and health.is_home_position_ok
                and health.is_armable):
            print("-- Position OK and vehicle armable, ready to fly")
            return


async def arm_with_retry(drone: System, attempts: int = 10, delay: float = 2.0) -> None:
    # Even after is_armable, a preflight check can briefly flap; retry transient
    # COMMAND_DENIED instead of crashing the whole mission on the first denial.
    for attempt in range(1, attempts + 1):
        try:
            await drone.action.arm()
            return
        except ActionError as error:
            if attempt == attempts:
                raise
            print(f"-- Arm denied (attempt {attempt}/{attempts}): {error}; retrying in {delay:.0f}s")
            await asyncio.sleep(delay)


async def run() -> None:
    drone = System()
    await drone.connect(system_address=CONNECTION)

    await wait_until_connected(drone)
    await wait_until_ready(drone)

    print("-- Arming")
    await arm_with_retry(drone)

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
