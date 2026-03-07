# VIAM Mahony IMU Filter

A [Viam](https://www.viam.com) modular component that implements the **Mahony AHRS filter** to fuse raw gyroscope and accelerometer data into stable orientation estimates. It exposes the result as a standard `movement_sensor` component. This filter calculates orientation using accelerometer and gryoscopic data and provides yaml configurations for the bias values and gains.   

---

## Table of Contents

- [Don't IMUs typically compute orientation?](#dont-imus-typically-compute-orientation)
- [What Is a Mahony Filter?](#what-is-a-mahony-filter)
- [Mahony vs. Kalman Filter](#mahony-vs-kalman-filter)
- [Module Details](#module-details)
- [Requirements](#requirements)
- [Installation](#installation)
- [Configuration](#configuration)
- [Reading Data with the Python SDK](#reading-data-with-the-python-sdk)
- [Local Development and Testing](#local-development-and-testing)
- [Tuning Tips](#tuning-tips)
- [How Orientation Is Reported](#how-orientation-is-reported)
- [Testing](#testing)
- [Next Steps](#next-steps)

---

## Don't IMUs typically compute orientation?

Not always! Some cheap IMUs and many high quality IMUs, like the [STIM318 IMU from Safran](https://safran-navigation-timing.com/product/stim318-inertial-measurement-unit-imu/), do not provide orientation outputs.  IMUs expose raw **angular velocity** (gyroscope), **linear acceleration** (accelerometer), and often a **heading** (magnetometer) . We typically also need **orientation** — roll, pitch, and yaw. Some IMUs compute this onboard, but three common problems push engineers to take control of the calculation themselves:

- **No onboard orientation** — some modules expose only raw registers, leaving fusion to the user.
- **Magnetometer interference** — IMUs that do output orientation typically fuse a magnetometer to stabilize yaw. In robotics, motors and power electronics can generate magnetic fields that corrupt this signal. Decoupling the magnetometer and accepting slow yaw drift is often a good trade-off.
- **Non-configurable filtering** — onboard firmware either has fixed or unwanted parameters that may not suit your application.

This module gives you control via two tunable gains (`kp`, `ki`) that behave like a standard PI controller — familiar to controls engineers and fast to iterate on, without needing to reason about noise covariance matrices as with a Kalman filter.

For further reading on the tradeoffs between these approaches, see:
- [Hackster.io — Quadcopter: Contrast of Kalman Filter with Mahony Filter](https://www.hackster.io/wzh_hackster/quadcopter-contrast-of-kalman-filter-with-mahony-filter-53aa95)
- [OlliW's Bastelseiten — IMU Data Fusing: Complementary, Kalman, and Mahony Filter](https://www.olliw.eu/2013/imu-data-fusing/)
- [GitHub — OpenIMUFilter: runnable demo comparing all three filters](https://github.com/hustcalm/OpenIMUFilter)

---

## What Is a Mahony Filter?

An Inertial Measurement Unit (IMU) provides two complementary but individually imperfect signals:

- **Gyroscope** — measures angular velocity accurately in the short term but drifts over time due to small bias errors that integrate into large orientation errors.
- **Accelerometer** — gives an absolute reference to gravity (and therefore roll and pitch) but is noisy and corrupted by any linear acceleration of the body.

A **Mahony filter** is a sensor fusion algorithm that combines both signals to get the best of each. It uses the accelerometer as a long-term correction signal to continuously counteract gyroscope drift, while relying on the gyroscope for fast, smooth short-term tracking. Internally it represents orientation as a **quaternion** — a four-component mathematical object that describes rotation in full 3D space without the gimbal lock problems of Euler angles.

The filter runs a proportional-integral (PI) feedback loop. On each update step it:

1. Integrates the gyroscope to propagate the current orientation estimate forward in time.
2. Computes the error between the accelerometer measurement and the gravity direction predicted by the current quaternion.
3. Applies a **proportional correction** (`kp`) to immediately push the estimate toward the accelerometer reference.
4. Accumulates an **integral correction** (`ki`) to cancel out persistent gyroscope bias over time.

The result is a smooth, drift-corrected orientation that updates in real time with very low computational cost.

---

## Mahony vs. Kalman Filter

A Kalman filter is often the first approach people reach for in sensor fusion problems. For an IMU it works, but carries some trade-offs compared to Mahony.

### Dimensionality

For some Kalman-based IMU filters (like the one in [rocheparadox/Kalman-Filter-Python-for-mpu6050](https://github.com/rocheparadox/Kalman-Filter-Python-for-mpu6050)) runs **two independent 1D filters** — one for roll, one for pitch. Yaw is often not estimated because there is no absolute yaw reference without a magnetometer. This works for some applications but means the filter cannot produce a full 3D orientation.

The Mahony filter operates on a **quaternion in full 3D space**. Roll, pitch, and yaw are all tracked simultaneously in a single unified state. Yaw will still drift over time without a magnetometer, but the orientation estimate is internally consistent and handles any attitude — including situations that would cause gimbal lock in a two-axis Euler approach.

### Computational Cost

A Kalman filter maintains a covariance matrix and computes a Kalman gain at every step. For a full 3D orientation Kalman filter this involves repeated matrix multiplications and inversions — expensive operations on small embedded processors or when running many sensors simultaneously.

The Mahony filter uses **vector cross products, dot products, and quaternion multiplication** — all "simple" arithmetic. It runs comfortably at hundreds of Hz on a Raspberry Pi alongside other robot workloads.

### Tuning

A Kalman filter requires you to specify process noise covariance (`Q`) and measurement noise covariance (`R`) matrices. These values can be difficult to determine, and can be easier with some empirical measurement of your specific sensor's noise characteristics.

Mahony has two scalar gains:

| Parameter | Effect |
|-----------|--------|
| `kp` | How aggressively the accelerometer corrects the gyro estimate. Higher = faster correction, more accelerometer noise in output. |
| `ki` | How aggressively persistent gyro bias is cancelled. Lower values are safer; set to `0` to disable. |

Good defaults (`kp=2.0`, `ki=0.005`) work well for many MEMS IMUs right out of the box.

### Summary

| | Mahony | 1D Kalman |
|---|---|---|
| Dimensionality | Full 3D quaternion | Roll + pitch only |
| Gimbal lock | No | Yes (at ±90°) |
| Computation | Very low | Moderate–high |
| Tuning parameters | 2 scalars | Noise matrices |
| Yaw tracking | Drifts (needs mag) | Not tracked |

For robotics applications where you need real-time full 3D orientation with minimal CPU overhead and easy tuning, Mahony can be a practical choice.

### When a Kalman filter is the better choice

Mahony is the right default for most robotics orientation problems, but a Kalman filter earns its place in certain situations:

- **Sensor fusion with unequal noise characteristics** — If your gyroscope and accelerometer have well-characterised, measurable noise (from a datasheet or calibration rig), a Kalman filter can use those exact noise covariances to weight the two signals optimally. Mahony's gains are effective but heuristic.
- **State estimation beyond orientation** — A Kalman filter naturally extends to jointly estimate position, velocity, and orientation in a single state vector. If you are doing full dead-reckoning navigation and already have a Kalman framework in place, adding orientation to it is straightforward.
- **Post-processing offline data** — A Kalman smoother (RTS smoother) can run backwards over a recorded dataset to produce estimates that are optimal given all past *and future* measurements. This is invaluable for trajectory reconstruction in research or mapping pipelines where latency is not a concern.
- **Formal uncertainty bounds** — The Kalman covariance matrix gives you a statistically grounded estimate of how uncertain your orientation estimate is at every timestep. If your downstream system needs to reason about uncertainty (e.g. a probabilistic planner or a safety monitor), that output is directly useful.

---

## Module Details

- **API**: `rdk:component:movement_sensor`
- **Model**: `viam-labs:mahony-imu-filter:mahony`
- **Supported outputs**: orientation, angular velocity, linear acceleration, compass heading

---

## Requirements

- **Python** 3.8 or later
- **pip** and **virtualenv** (or `python3-venv`) — the `setup.sh` script will attempt to install `python3-venv` automatically on Debian/Ubuntu if missing
- **viam-server** 0.1 or later, installed via [viam-agent](https://docs.viam.com/manage/fleet/provision/setup/) or directly from the [Viam downloads page](https://docs.viam.com/get-started/installation/)
- A [Viam account](https://app.viam.com) with a configured machine
- A movement sensor component providing **angular velocity** and **linear acceleration** (any IMU supported by Viam, or the built-in `rdk:builtin:fake` sensor for testing)

The Python dependencies are installed automatically into a local virtual environment (`venv/`) the first time `run.sh` is executed — no manual `pip install` is needed for deployment.

For local development and running `test.py` directly, install dependencies manually:

```bash
python3 -m venv venv
venv/bin/pip install -r requirements.txt
```

---

## Installation

### 1. Clone the repository onto your robot's computer

```bash
git clone https://github.com/viam-labs/mahony-imu-filter.git
cd mahony-imu-filter
```

### 2. Add the module to your machine on app.viam.com

Navigate to your machine → **Config** tab → edit JSON. Add the following to the `modules` array:

```json
{
  "type": "local",
  "name": "mahony-imu-filter",
  "executable_path": "/path/to/mahony-imu-filter/run.sh"
}
```

Save the config. Viam will automatically run `setup.sh` to create a Python virtual environment and install dependencies the first time the module starts.

---

## Configuration

### Required attributes

| Attribute | Type | Description |
|-----------|------|-------------|
| `gyroscope` | string | Name of a `movement_sensor` component that provides `get_angular_velocity()` |
| `accelerometer` | string | Name of a `movement_sensor` component that provides `get_linear_acceleration()` |

> If your IMU is a single component that provides both (most are), set both attributes to the same component name.

### Optional attributes

| Attribute | Type | Default | Description |
|-----------|------|---------|-------------|
| `kp` | float | `2.0` | Proportional gain |
| `ki` | float | `0.005` | Integral gain |
| `gyro_bias` | list[float] | `[0, 0, 0]` | Known gyroscope bias in rad/s to subtract before filtering |
| `accel_bias` | list[float] | `[0, 0, 0]` | Known accelerometer bias in m/s² to subtract before filtering |

### Example config with a real IMU

```json
{
  "name": "imu",
  "api": "rdk:component:movement_sensor",
  "model": "your-imu-model-here",
  "attributes": {}
},
{
  "name": "mahony",
  "api": "rdk:component:movement_sensor",
  "model": "viam-labs:mahony-imu-filter:mahony",
  "attributes": {
    "gyroscope": "imu",
    "accelerometer": "imu",
    "kp": 2.0,
    "ki": 0.005,
    "gyro_bias": [0.0, 0.0, 0.0],
    "accel_bias": [0.0, 0.0, 0.0]
  },
  "depends_on": ["imu"]
}
```

### Example config with the built-in fake sensor (for testing)

This is a complete working config you can paste directly into the JSON editor on app.viam.com to verify the module is running before connecting real hardware. It uses Viam's built-in `rdk:builtin:fake` movement sensor as a stand-in IMU. Note the slightly lower gains (`kp: 1`, `ki: 0.002`) which work well with the fake sensor's output.

```json
{
  "components": [
    {
      "name": "fake-imu",
      "api": "rdk:component:movement_sensor",
      "model": "rdk:builtin:fake",
      "attributes": {}
    },
    {
      "name": "mahony",
      "namespace": "rdk",
      "type": "movement_sensor",
      "model": "viam-labs:mahony-imu-filter:mahony",
      "attributes": {
        "gyro_bias": [0, 0, 0],
        "accel_bias": [0, 0, 0],
        "gyroscope": "fake-imu",
        "accelerometer": "fake-imu",
        "kp": 1,
        "ki": 0.002
      },
      "depends_on": ["fake-imu"]
    }
  ],
  "modules": [
    {
      "type": "local",
      "name": "mahony-imu-filter",
      "executable_path": "/path/to/mahony-imu-filter/run.sh"
    }
  ]
}
```

> **⚠️ Update the executable path before saving.**
> Replace `/path/to/mahony-imu-filter/run.sh` with the absolute path to `run.sh` on your machine, for example:
> ```
> /home/youruser/mahony-imu-filter/run.sh
> ```
> The module will fail to start silently if this path is wrong.

## Checking the configuration in VIAM

Once the config is saved and the module has started, navigate to the **Control** tab on app.viam.com and select the `mahony` component. You should see all outputs updating in real time:

![Viam Control tab showing the Mahony filter running with orientation, angular velocity, linear acceleration, and compass heading outputs](docs/control_tab.png)

The component status will show **Ready** in green when the filter is running correctly. `GetOrientation` reports the axis-angle rotation, `GetAngularVelocity` and `GetLinearAcceleration` show the bias-corrected sensor values, and `GetCompassHeading` gives the yaw as a compass bearing. The HDOP/VDOP fields under `GetAccuracy` will show NaN — this is expected, as those are GPS-specific fields that do not apply to an IMU filter.

---

## Reading Data with the Python SDK

Install the SDK:

```bash
pip install viam-sdk
```

Connect and query the filter:

```python
import asyncio
from viam.robot.client import RobotClient
from viam.rpc.dial import Credentials, DialOptions
from viam.components.movement_sensor import MovementSensor

async def main():
    async with await RobotClient.at_address(
        "your-machine.viam.cloud",
        RobotClient.Options(
            dial_options=DialOptions(
                credentials=Credentials(
                    type="robot-location-secret",
                    payload="YOUR_LOCATION_SECRET",
                )
            )
        ),
    ) as robot:
        mahony = MovementSensor.from_robot(robot, "mahony")

        # Full 3D orientation as axis-angle (degrees)
        orientation = await mahony.get_orientation()
        print(f"Orientation — axis: ({orientation.o_x:.3f}, {orientation.o_y:.3f}, {orientation.o_z:.3f}), theta: {orientation.theta:.2f}°")

        # Bias-corrected angular velocity from gyroscope (rad/s)
        ang_vel = await mahony.get_angular_velocity()
        print(f"Angular velocity — x: {ang_vel.x:.4f}, y: {ang_vel.y:.4f}, z: {ang_vel.z:.4f} rad/s")

        # Bias-corrected linear acceleration (m/s²)
        lin_acc = await mahony.get_linear_acceleration()
        print(f"Linear acceleration — x: {lin_acc.x:.4f}, y: {lin_acc.y:.4f}, z: {lin_acc.z:.4f} m/s²")

        # Compass heading derived from yaw (degrees, 0–360)
        heading = await mahony.get_compass_heading()
        print(f"Compass heading: {heading:.2f}°")

asyncio.run(main())
```

---

## Local Development and Testing

To run and test the module locally without connecting to app.viam.com:

```bash
# Install viam-server (if not already installed via viam-agent)
export PATH=$PATH:/opt/viam/bin

# Terminal 1 — start a local viam-server with the test config
viam-server -config local_config.json

# Terminal 2 — run the test polling script
venv/bin/python test.py
```

The `local_config.json` uses the built-in `rdk:builtin:fake` movement sensor and polls the Mahony filter output at 10 Hz for 5 seconds, printing orientation, angular velocity, linear acceleration, and compass heading.

---

## Tuning Tips

- **Filter slow to correct tilt?** Increase `kp`. Values between `1.0` and `10.0` are typical.
- **Output is noisy / shaky?** Decrease `kp`. The filter is overcorrecting toward the accelerometer.
- **Gyro drifting despite `ki`?** Measure your gyro's zero-rate output and populate `gyro_bias` with those values. This removes the offset before the filter runs and lets `ki` handle only residual drift.
- **Yaw drifting?** This is expected without a magnetometer. Add a magnetometer-capable IMU and extend the filter with a `get_compass_heading()` correction to stabilize yaw.

### Measuring gyro bias

Leave your robot completely stationary for a few seconds and average the raw angular velocity readings. Those averages are your bias values:

```python
import asyncio
from viam.robot.client import RobotClient
from viam.rpc.dial import Credentials, DialOptions
from viam.components.movement_sensor import MovementSensor

async def measure_bias(samples=200):
    async with await RobotClient.at_address(
        "your-machine.viam.cloud",
        RobotClient.Options(
            dial_options=DialOptions(
                credentials=Credentials(
                    type="robot-location-secret",
                    payload="YOUR_LOCATION_SECRET",
                )
            )
        ),
    ) as robot:
        imu = MovementSensor.from_robot(robot, "imu")
        readings = []
        for _ in range(samples):
            av = await imu.get_angular_velocity()
            readings.append((av.x, av.y, av.z))
            await asyncio.sleep(0.01)

        bias = [sum(r[i] for r in readings) / len(readings) for i in range(3)]
        print(f"gyro_bias: {bias}")

asyncio.run(measure_bias())
```

Paste the printed values into your `gyro_bias` config attribute. Similarly, with the robot level and stationary, the accelerometer should read `[0, 0, 9.81]` — any deviation from that is your `accel_bias`.

---

## Testing

The module includes a suite of 23 unit tests covering the filter mathematics, axis-angle conversion, bias correction, and the async public API. Tests run entirely offline — no viam-server or physical hardware required.

### Run the tests

```bash
# From the repo root, with the virtual environment active
venv/bin/python -m pytest tests/ -v
```

### Test coverage

| Test class | What is verified |
|---|---|
| `TestMahonyUpdateIdentity` | Quaternion stays at identity with gravity pointing down; unit norm is preserved after many iterations |
| `TestMahonyUpdateZeroAccel` | Zero accelerometer magnitude skips the update without modifying state |
| `TestMahonyConvergesToLevel` | Filter converges from a 45° tilted initial condition back to level orientation |
| `TestMahonyGyroIntegration` | Pure gyro rotation (no accel correction) accumulates to the expected angle |
| `TestMahonyIntegralFeedback` | `ki` accumulates the error integral; roll drift from an X-axis bias is reduced; integral stays zero when `ki=0` |
| `TestQuaternionToAxisAngle` | Identity maps to zero theta; 90° Z rotation produces correct axis and angle; axis vector is always unit length |
| `TestCompassHeading` | Identity heading is 0°; heading is always within `[0°, 360°)` |
| `TestBiasCorrection` | Gyro and accelerometer biases are correctly subtracted from raw readings |
| `TestAsyncAPI` | All public methods return correct types via mock sensors; cache TTL prevents double sensor fetch; bias subtraction flows through to output |

### Adding tests

New tests should be added to `tests/test_mahony_filter.py`. The `make_filter()` and `mock_sensor()` helpers in that file make it straightforward to construct isolated filter instances and inject controlled sensor readings without any Viam infrastructure.

---

## How Orientation Is Reported

Viam represents orientation as an **axis-angle**: a unit vector `(o_x, o_y, o_z)` describing the rotation axis and a scalar `theta` in degrees describing how far the body has rotated around that axis from its starting position.

When the filter starts, the quaternion is initialized to the identity rotation — no rotation at all. As the robot moves, `theta` grows and the axis vector tracks the dominant rotation direction. If you need roll, pitch, and yaw (Euler angles) you can derive them from the quaternion:

```python
import math

def quaternion_to_euler(o_x, o_y, o_z, theta_deg):
    """Convert Viam axis-angle orientation to roll, pitch, yaw in degrees."""
    theta = math.radians(theta_deg)
    half = theta / 2
    s = math.sin(half)
    q = (math.cos(half), o_x * s, o_y * s, o_z * s)  # w, x, y, z

    roll  = math.degrees(math.atan2(2*(q[0]*q[1] + q[2]*q[3]),
                                     1 - 2*(q[1]**2 + q[2]**2)))
    pitch = math.degrees(math.asin( 2*(q[0]*q[2] - q[3]*q[1])))
    yaw   = math.degrees(math.atan2(2*(q[0]*q[3] + q[1]*q[2]),
                                     1 - 2*(q[2]**2 + q[3]**2)))
    return roll, pitch, yaw
```

---

## Next Steps

### Linear velocity estimation

The current module returns zero for `get_linear_velocity()` — the Mahony filter produces orientation only. Estimating linear velocity from an IMU requires integrating the linear acceleration, and any small accelerometer bias or noise accumulates. This is known as **integration drift** and makes open-loop dead-reckoning from a standalone IMU challenging. This module does not address linear velocity, but given how important that estimation is, that would be a great focus area.

There are several practical approaches to adding linear velocity support:

- **Fuse with wheel odometry** — if your robot has encoders, combine the encoder-derived velocity with the IMU orientation to get a body-frame velocity estimate. The IMU fills in high-frequency dynamics between encoder ticks; the encoders prevent the long-term drift that integration alone would cause.

- **Fuse with GPS or a positioning system** — a GPS fix provides an absolute velocity reference that can be combined with the IMU using an extended Kalman filter. 

- **Use a zero-velocity update (ZUPT)** — detect when the robot is stationary (accelerometer magnitude ≈ 9.81 m/s², gyroscope magnitude ≈ 0) and reset the integrated velocity to zero at those moments. This significantly reduces drift for robots that stop periodically.

Adding any of these approaches would require extending the filter state, adding new dependency components (encoders, GPS), and enabling `linear_velocity_supported` in `get_properties()`.
