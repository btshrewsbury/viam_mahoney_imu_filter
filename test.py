"""
Test script for the Mahony IMU filter module.

Requires viam-server running locally:
    viam-server -config local_config.json

Usage:
    venv/bin/python test.py
"""

import asyncio
import math

from viam.components.movement_sensor import MovementSensor
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions

ADDRESS = "localhost:8080"
SENSOR_NAME = "mahony"
POLL_HZ = 10       # samples per second
DURATION_S = 5     # how long to poll


def fmt_vec(v) -> str:
    return f"({v.x:+.4f}, {v.y:+.4f}, {v.z:+.4f})"


async def main():
    print(f"Connecting to viam-server at {ADDRESS} ...")
    async with await RobotClient.at_address(
        ADDRESS,
        RobotClient.Options(
            disable_sessions=True,
            dial_options=DialOptions(insecure=True),
        ),
    ) as robot:
        # Wait for module components to finish registering
        for attempt in range(10):
            names = [r.name for r in robot.resource_names]
            if SENSOR_NAME in names:
                break
            print(f"  Waiting for '{SENSOR_NAME}' to appear... (resources: {names})")
            await asyncio.sleep(1.0)
            await robot.refresh()
        else:
            print(f"ERROR: '{SENSOR_NAME}' never appeared. Resources: {names}")
            return

        print(f"Connected. Resources: {[r.name for r in robot.resource_names]}\n")

        sensor = MovementSensor.from_robot(robot, SENSOR_NAME)

        # Print supported capabilities
        props = await sensor.get_properties()
        print("=== Properties ===")
        print(f"  orientation_supported:          {props.orientation_supported}")
        print(f"  angular_velocity_supported:     {props.angular_velocity_supported}")
        print(f"  linear_acceleration_supported:  {props.linear_acceleration_supported}")
        print(f"  linear_velocity_supported:      {props.linear_velocity_supported}")
        print(f"  compass_heading_supported:      {props.compass_heading_supported}")
        print()

        print(f"=== Polling '{SENSOR_NAME}' for {DURATION_S}s at {POLL_HZ}Hz ===")
        print(f"{'t(s)':>6}  {'orientation (ox,oy,oz,theta_deg)':^40}  "
              f"{'ang_vel rad/s (x,y,z)':^30}  {'lin_accel m/s² (x,y,z)':^30}  {'heading°':>8}")
        print("-" * 125)

        interval = 1.0 / POLL_HZ
        for i in range(POLL_HZ * DURATION_S):
            t = i * interval

            orientation, angular_velocity, linear_acceleration, heading = await asyncio.gather(
                sensor.get_orientation(),
                sensor.get_angular_velocity(),
                sensor.get_linear_acceleration(),
                sensor.get_compass_heading(),
            )

            ori_str = (f"({orientation.o_x:+.3f},{orientation.o_y:+.3f},"
                       f"{orientation.o_z:+.3f},{orientation.theta:+.2f}°)")
            print(
                f"{t:6.2f}  {ori_str:^40}  "
                f"{fmt_vec(angular_velocity):^30}  "
                f"{fmt_vec(linear_acceleration):^30}  "
                f"{heading:8.2f}"
            )

            await asyncio.sleep(interval)

        print("\nDone.")


asyncio.run(main())
