#!/usr/bin/env python3
"""
Fly a square with PX4 SITL via MAVSDK.

Sequence:
  1. Connect to the PX4 SITL instance (UDP, forwarded out of the Docker container).
  2. Wait for a healthy GPS / home position.
  3. Arm and take off to TAKEOFF_ALT metres.
  4. Switch to Offboard mode and fly a square of side SIDE metres at that altitude.
  5. Return to the start corner, land, and disarm.

Square is flown in the local NED frame (North-East-Down), so it does not
depend on the vehicle's GPS coordinates — (0,0) is wherever it took off.
"""

import asyncio

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

# --- tunables ---------------------------------------------------------------
CONNECTION = "udpin://0.0.0.0:14540"  # PX4 offboard port forwarded by the container
TAKEOFF_ALT = 5.0   # metres above takeoff point
SIDE = 10.0         # square side length in metres
SETTLE = 8.0        # seconds to let the vehicle reach each corner
# ----------------------------------------------------------------------------

# Corners of the square in NED. Down is negative for "up", so altitude = -TAKEOFF_ALT.
# Yaw (deg) points the nose along the direction of travel for a nicer flight.
DOWN = -TAKEOFF_ALT
WAYPOINTS = [
    PositionNedYaw(0.0,  0.0,  DOWN,   0.0),   # start / hover
    PositionNedYaw(SIDE, 0.0,  DOWN,   0.0),   # North
    PositionNedYaw(SIDE, SIDE, DOWN,  90.0),   # East
    PositionNedYaw(0.0,  SIDE, DOWN, 180.0),   # South
    PositionNedYaw(0.0,  0.0,  DOWN, 270.0),   # West -> back to start
]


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

    print(f"-- Taking off to {TAKEOFF_ALT} m")
    await drone.action.set_takeoff_altitude(TAKEOFF_ALT)
    await drone.action.takeoff()
    await asyncio.sleep(10)  # let it climb and stabilise

    # Offboard needs at least one setpoint before it will start.
    print("-- Starting Offboard mode")
    await drone.offboard.set_position_ned(WAYPOINTS[0])
    try:
        await drone.offboard.start()
    except OffboardError as error:
        print(f"Offboard start failed: {error._result.result}; disarming")
        await drone.action.disarm()
        return

    print("-- Flying the square")
    for i, wp in enumerate(WAYPOINTS):
        print(f"   corner {i}: N={wp.north_m:.0f} E={wp.east_m:.0f} alt={-wp.down_m:.0f}")
        await drone.offboard.set_position_ned(wp)
        await asyncio.sleep(SETTLE)

    print("-- Stopping Offboard mode")
    await drone.offboard.stop()

    print("-- Landing")
    await drone.action.land()

    # Wait until PX4 reports the vehicle is no longer in air, then finish.
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print("-- Landed")
            break

    print("-- Done")


if __name__ == "__main__":
    asyncio.run(run())
