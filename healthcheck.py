#!/usr/bin/env python3
"""Quick MAVSDK probe: connect and print health flags for ~30s, then exit."""
import asyncio
from mavsdk import System

async def main():
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("connecting...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            print("connected")
            break
    n = 0
    async for h in drone.telemetry.health():
        print(f"gyro={h.is_gyrometer_calibration_ok} accel={h.is_accelerometer_calibration_ok} "
              f"mag={h.is_magnetometer_calibration_ok} local_pos={h.is_local_position_ok} "
              f"global_pos={h.is_global_position_ok} home={h.is_home_position_ok} "
              f"armable={h.is_armable}")
        n += 1
        if n >= 15:
            break

asyncio.run(asyncio.wait_for(main(), timeout=40))
