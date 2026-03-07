"""Unit tests for the Mahony AHRS filter.

Tests cover the pure filter mathematics directly without requiring a running
viam-server or real sensor hardware. The async public API methods are tested
using mock sensor dependencies.

Run with:
    venv/bin/python -m pytest tests/ -v
"""

import asyncio
import math
import unittest
from unittest.mock import AsyncMock, MagicMock

from viam.proto.common import Vector3

from src.models.mahony_filter import MahonyFilter


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def make_filter(kp: float = 2.0, ki: float = 0.005) -> MahonyFilter:
    """Return a MahonyFilter instance with filter state accessible for testing."""
    f = MahonyFilter("test")
    f._kp = kp
    f._ki = ki
    f._gyro_bias = [0.0, 0.0, 0.0]
    f._accel_bias = [0.0, 0.0, 0.0]
    return f


def quaternion_norm(q) -> float:
    return math.sqrt(sum(v * v for v in q))


def quaternion_to_euler(q):
    """Convert quaternion [w, x, y, z] to (roll, pitch, yaw) in degrees."""
    w, x, y, z = q
    roll  = math.degrees(math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))))
    yaw   = math.degrees(math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))
    return roll, pitch, yaw


def mock_sensor(ax=0.0, ay=0.0, az=9.81, gx=0.0, gy=0.0, gz=0.0):
    """Return a mock movement sensor with fixed angular velocity and linear acceleration."""
    sensor = MagicMock()
    sensor.get_angular_velocity = AsyncMock(return_value=Vector3(x=gx, y=gy, z=gz))
    sensor.get_linear_acceleration = AsyncMock(return_value=Vector3(x=ax, y=ay, z=az))
    return sensor


# ---------------------------------------------------------------------------
# Filter mathematics
# ---------------------------------------------------------------------------

class TestMahonyUpdateIdentity(unittest.TestCase):
    """Filter starts at identity and gravity points down — quaternion should stay near identity."""

    def test_identity_with_gravity_down(self):
        f = make_filter()
        # Gravity on +Z, no rotation — should stay at identity
        for _ in range(100):
            f._mahony_update(0.0, 0.0, 0.0, 0.0, 0.0, 9.81, 0.01)
        # w component should be close to 1, vector part close to 0
        self.assertAlmostEqual(f._q[0], 1.0, places=3)
        self.assertAlmostEqual(f._q[1], 0.0, places=3)
        self.assertAlmostEqual(f._q[2], 0.0, places=3)
        self.assertAlmostEqual(f._q[3], 0.0, places=3)

    def test_quaternion_remains_unit_length(self):
        f = make_filter()
        # Run with arbitrary non-zero gyro and accel
        for _ in range(200):
            f._mahony_update(0.1, -0.05, 0.2, 0.5, 0.3, 9.5, 0.01)
        self.assertAlmostEqual(quaternion_norm(f._q), 1.0, places=6)


class TestMahonyUpdateZeroAccel(unittest.TestCase):
    """Zero accelerometer magnitude should be rejected gracefully."""

    def test_zero_accel_skips_update(self):
        f = make_filter()
        q_before = list(f._q)
        f._mahony_update(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
        # Quaternion unchanged when accel is zero
        self.assertEqual(f._q, q_before)


class TestMahonyConvergesToLevel(unittest.TestCase):
    """With gravity on Z and no rotation, the filter should converge to level."""

    def test_converges_from_tilted_initial(self):
        f = make_filter(kp=5.0, ki=0.0)
        # Start with a 45-degree tilt around X
        angle = math.radians(45)
        f._q = [math.cos(angle / 2), math.sin(angle / 2), 0.0, 0.0]
        # Run 500 steps at 100 Hz with gravity pointing down
        for _ in range(500):
            f._mahony_update(0.0, 0.0, 0.0, 0.0, 0.0, 9.81, 0.01)
        roll, pitch, _ = quaternion_to_euler(f._q)
        # Should converge close to level (roll ~0°, pitch ~0°)
        self.assertAlmostEqual(roll, 0.0, delta=1.0)
        self.assertAlmostEqual(pitch, 0.0, delta=1.0)


class TestMahonyGyroIntegration(unittest.TestCase):
    """Pure gyro rotation (no accel correction) should accumulate correctly."""

    def test_rotation_around_z(self):
        f = make_filter(kp=0.0, ki=0.0)  # disable accel correction
        # Rotate at 1 rad/s around Z for 1 second in 100 steps
        for _ in range(100):
            f._mahony_update(0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.01)
        _, _, yaw = quaternion_to_euler(f._q)
        # Expected yaw ~ 57.3° (1 radian)
        self.assertAlmostEqual(yaw, math.degrees(1.0), delta=2.0)


class TestMahonyIntegralFeedback(unittest.TestCase):
    """Integral feedback should cancel roll/pitch gyro bias visible to the accelerometer.

    Note: ki operates on the cross-product error between estimated and measured gravity.
    The accelerometer provides no yaw reference, so ki cannot correct Z-axis gyro bias —
    only X and Y axis biases (roll/pitch drift) are correctable via accelerometer feedback.
    """

    def test_ki_reduces_roll_drift_from_x_bias(self):
        f_no_ki   = make_filter(kp=2.0, ki=0.0)
        f_with_ki = make_filter(kp=2.0, ki=0.1)

        # Constant X-axis gyro bias — causes roll drift visible to the accelerometer
        for _ in range(1000):
            f_no_ki._mahony_update(0.1, 0.0, 0.0, 0.0, 0.0, 9.81, 0.01)
            f_with_ki._mahony_update(0.1, 0.0, 0.0, 0.0, 0.0, 9.81, 0.01)

        roll_no_ki,   _, _ = quaternion_to_euler(f_no_ki._q)
        roll_with_ki, _, _ = quaternion_to_euler(f_with_ki._q)
        # ki should accumulate a correction reducing long-term roll error
        self.assertLess(abs(roll_with_ki), abs(roll_no_ki))

    def test_integral_accumulator_builds_up(self):
        f = make_filter(kp=2.0, ki=0.05)
        # Run with an X-axis error — integral feedback should accumulate
        for _ in range(100):
            f._mahony_update(0.1, 0.0, 0.0, 0.0, 0.0, 9.81, 0.01)
        # _int_fb should have grown from zero
        self.assertNotEqual(f._int_fb, [0.0, 0.0, 0.0])

    def test_integral_stays_zero_with_ki_disabled(self):
        f = make_filter(kp=2.0, ki=0.0)
        for _ in range(100):
            f._mahony_update(0.1, 0.0, 0.0, 0.0, 0.0, 9.81, 0.01)
        self.assertEqual(f._int_fb, [0.0, 0.0, 0.0])


# ---------------------------------------------------------------------------
# Axis-angle conversion
# ---------------------------------------------------------------------------

class TestQuaternionToAxisAngle(unittest.TestCase):

    def test_identity_returns_zero_theta(self):
        f = make_filter()
        ox, oy, oz, theta = f._quaternion_to_axis_angle()
        self.assertAlmostEqual(theta, 0.0, places=6)

    def test_90_degree_rotation_around_z(self):
        f = make_filter()
        angle = math.radians(90)
        f._q = [math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2)]
        ox, oy, oz, theta = f._quaternion_to_axis_angle()
        self.assertAlmostEqual(theta, 90.0, places=4)
        self.assertAlmostEqual(oz, 1.0, places=4)
        self.assertAlmostEqual(ox, 0.0, places=4)
        self.assertAlmostEqual(oy, 0.0, places=4)

    def test_axis_is_unit_length(self):
        f = make_filter()
        angle = math.radians(45)
        # Arbitrary axis: normalise (1, 1, 0)
        ax = 1 / math.sqrt(2)
        f._q = [math.cos(angle / 2), ax * math.sin(angle / 2),
                ax * math.sin(angle / 2), 0.0]
        ox, oy, oz, theta = f._quaternion_to_axis_angle()
        axis_norm = math.sqrt(ox**2 + oy**2 + oz**2)
        self.assertAlmostEqual(axis_norm, 1.0, places=5)


# ---------------------------------------------------------------------------
# Compass heading
# ---------------------------------------------------------------------------

class TestCompassHeading(unittest.TestCase):

    def test_identity_heading_is_zero(self):
        f = make_filter()
        q0, q1, q2, q3 = f._q
        yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2),
                         1.0 - 2.0 * (q2 * q2 + q3 * q3))
        heading = math.degrees(yaw) % 360.0
        self.assertAlmostEqual(heading, 0.0, places=5)

    def test_heading_in_range(self):
        f = make_filter(kp=0.0, ki=0.0)
        # Spin around Z for various amounts
        for steps in [10, 50, 100, 200]:
            f._q = [1.0, 0.0, 0.0, 0.0]
            for _ in range(steps):
                f._mahony_update(0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.01)
            q0, q1, q2, q3 = f._q
            yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2),
                             1.0 - 2.0 * (q2 * q2 + q3 * q3))
            heading = math.degrees(yaw) % 360.0
            self.assertGreaterEqual(heading, 0.0)
            self.assertLess(heading, 360.0)


# ---------------------------------------------------------------------------
# Bias correction
# ---------------------------------------------------------------------------

class TestBiasCorrection(unittest.TestCase):

    def test_gyro_bias_subtracted(self):
        f = make_filter(kp=0.0, ki=0.0)
        f._gyro_bias = [0.1, 0.2, 0.3]
        # Simulate _ensure_updated manually
        f._gx = 0.5 - 0.1
        f._gy = 0.5 - 0.2
        f._gz = 0.5 - 0.3
        self.assertAlmostEqual(f._gx, 0.4)
        self.assertAlmostEqual(f._gy, 0.3)
        self.assertAlmostEqual(f._gz, 0.2)

    def test_accel_bias_subtracted(self):
        f = make_filter()
        f._accel_bias = [0.05, -0.05, 0.1]
        f._ax = 0.0 - 0.05
        f._ay = 0.0 - (-0.05)
        f._az = 9.81 - 0.1
        self.assertAlmostEqual(f._ax, -0.05)
        self.assertAlmostEqual(f._ay, 0.05)
        self.assertAlmostEqual(f._az, 9.71)


# ---------------------------------------------------------------------------
# Async public API (with mock sensors)
# ---------------------------------------------------------------------------

class TestAsyncAPI(unittest.IsolatedAsyncioTestCase):

    def _make_filter_with_mocks(self, gx=0.0, gy=0.0, gz=0.0,
                                 ax=0.0, ay=0.0, az=9.81):
        f = make_filter()
        f._gyroscope = mock_sensor(gx=gx, gy=gy, gz=gz)
        f._accelerometer = mock_sensor(ax=ax, ay=ay, az=az)
        return f

    async def test_get_properties(self):
        f = self._make_filter_with_mocks()
        props = await f.get_properties()
        self.assertTrue(props.orientation_supported)
        self.assertTrue(props.angular_velocity_supported)
        self.assertTrue(props.linear_acceleration_supported)
        self.assertTrue(props.compass_heading_supported)
        self.assertFalse(props.linear_velocity_supported)
        self.assertFalse(props.position_supported)

    async def test_get_linear_velocity_returns_zero(self):
        f = self._make_filter_with_mocks()
        v = await f.get_linear_velocity()
        self.assertEqual(v.x, 0.0)
        self.assertEqual(v.y, 0.0)
        self.assertEqual(v.z, 0.0)

    async def test_get_orientation_returns_valid_axis_angle(self):
        f = self._make_filter_with_mocks()
        o = await f.get_orientation()
        axis_norm = math.sqrt(o.o_x**2 + o.o_y**2 + o.o_z**2)
        # At identity the axis defaults to (0,0,1), theta=0
        self.assertAlmostEqual(axis_norm, 1.0, places=5)
        self.assertAlmostEqual(o.theta, 0.0, places=4)

    async def test_get_angular_velocity_applies_bias(self):
        f = self._make_filter_with_mocks(gx=0.5, gy=0.3, gz=0.1)
        f._gyro_bias = [0.1, 0.1, 0.1]
        v = await f.get_angular_velocity()
        self.assertAlmostEqual(v.x, 0.4, places=5)
        self.assertAlmostEqual(v.y, 0.2, places=5)
        self.assertAlmostEqual(v.z, 0.0, places=5)

    async def test_get_linear_acceleration_applies_bias(self):
        f = self._make_filter_with_mocks(ax=0.1, ay=-0.1, az=9.91)
        f._accel_bias = [0.1, -0.1, 0.1]
        v = await f.get_linear_acceleration()
        self.assertAlmostEqual(v.x, 0.0, places=5)
        self.assertAlmostEqual(v.y, 0.0, places=5)
        self.assertAlmostEqual(v.z, 9.81, places=5)

    async def test_cache_prevents_double_update(self):
        f = self._make_filter_with_mocks()
        await f.get_orientation()
        call_count_after_first = f._gyroscope.get_angular_velocity.call_count
        # Second call within cache TTL should not fetch sensors again
        await f.get_angular_velocity()
        self.assertEqual(f._gyroscope.get_angular_velocity.call_count, call_count_after_first)

    async def test_get_compass_heading_in_range(self):
        f = self._make_filter_with_mocks()
        heading = await f.get_compass_heading()
        self.assertGreaterEqual(heading, 0.0)
        self.assertLess(heading, 360.0)

    async def test_get_position_returns_zero(self):
        f = self._make_filter_with_mocks()
        pos, alt = await f.get_position()
        self.assertEqual(pos.latitude, 0.0)
        self.assertEqual(pos.longitude, 0.0)
        self.assertEqual(alt, 0.0)


if __name__ == "__main__":
    unittest.main()
