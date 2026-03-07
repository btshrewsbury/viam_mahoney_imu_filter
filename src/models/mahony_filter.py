import math
import time
from typing import Any, ClassVar, Dict, List, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.movement_sensor import MovementSensor
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import GeoPoint, Orientation, ResourceName, Vector3
from viam.proto.component.movementsensor import GetAccuracyResponse
from viam.resource.base import ResourceBase
from viam.resource.registry import Registry, ResourceCreatorRegistration
from viam.resource.types import Model, ModelFamily

LOGGER = getLogger(__name__)

# If multiple API methods are called within this window, reuse the cached filter state
# rather than re-fetching sensors and re-running the update step.
_CACHE_TTL = 0.005  # 5 ms

# Default gains for the Mahony complementary filter
_DEFAULT_KP = 2.0    # proportional gain
_DEFAULT_KI = 0.005  # integral gain


class MahonyFilter(MovementSensor):
    """Viam movement sensor that estimates 3D orientation using the Mahony AHRS filter.

    The Mahony filter is a complementary filter that fuses gyroscope angular velocity
    (rad/s) and accelerometer linear acceleration (m/s²) into a quaternion orientation
    estimate. It uses a proportional-integral (PI) feedback loop to correct gyroscope
    drift using the accelerometer's gravity reference vector.

    The filter is computationally lightweight — it requires only vector arithmetic and
    quaternion integration with no matrix inversions — making it suitable for real-time
    use on embedded hardware such as a Raspberry Pi.

    Orientation is reported as a Viam axis-angle (o_x, o_y, o_z, theta_deg).
    Angular velocity and linear acceleration are returned with configured biases removed.
    Compass heading is derived from the yaw component of the quaternion and will drift
    over time without a magnetometer correction.

    Viam config attributes:
        gyroscope (str):
            Name of the movement_sensor component that supplies get_angular_velocity().
            Required.
        accelerometer (str):
            Name of the movement_sensor component that supplies get_linear_acceleration().
            Required. May be the same component as gyroscope.
        kp (float):
            Proportional gain. Controls how aggressively the accelerometer corrects the
            gyroscope estimate. Higher values give faster tilt correction but pass more
            accelerometer noise into the orientation output. Default: 2.0.
        ki (float):
            Integral gain. Controls how quickly persistent gyroscope bias is removed.
            Set to 0 to disable integral feedback entirely. Default: 0.005.
        gyro_bias (list[float]):
            Known zero-rate gyroscope offset [x, y, z] in rad/s, subtracted from each
            gyroscope reading before the filter update. Measure by averaging readings
            while stationary. Default: [0, 0, 0].
        accel_bias (list[float]):
            Known accelerometer offset [x, y, z] in m/s², subtracted from each reading
            before the filter update. With the sensor level and stationary the corrected
            reading should be [0, 0, 9.81]. Default: [0, 0, 0].
    """

    MODEL: ClassVar[Model] = Model(ModelFamily("viam-labs", "mahony-imu-filter"), "mahony")

    def __init__(self, name: str):
        super().__init__(name)
        # Quaternion state [w, x, y, z]
        self._q: List[float] = [1.0, 0.0, 0.0, 0.0]
        # Integral feedback accumulator
        self._int_fb: List[float] = [0.0, 0.0, 0.0]
        # Timing
        self._last_update: Optional[float] = None
        self._last_sensor_time: Optional[float] = None
        # Cached bias-corrected sensor readings
        self._gx = self._gy = self._gz = 0.0
        self._ax = self._ay = self._az = 0.0
        # Dependencies
        self._gyroscope: Optional[MovementSensor] = None
        self._accelerometer: Optional[MovementSensor] = None
        # Gains
        self._kp: float = _DEFAULT_KP
        self._ki: float = _DEFAULT_KI
        # Biases
        self._gyro_bias: List[float] = [0.0, 0.0, 0.0]
        self._accel_bias: List[float] = [0.0, 0.0, 0.0]

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        """Construct and configure a MahonyFilter instance.

        Called by viam-server when the component is first created or after a config change
        that requires a full rebuild. Delegates to reconfigure() for all setup.
        """
        sensor = cls(config.name)
        sensor.reconfigure(config, dependencies)
        return sensor

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        """Validate the component config and return required dependency names.

        Returns:
            A tuple of (dependencies, errors). Dependencies are the component names
            that must be resolved before new() is called.

        Raises:
            ValueError: if 'gyroscope' or 'accelerometer' attributes are missing.
        """
        fields = config.attributes.fields
        required = ["gyroscope", "accelerometer"]
        for key in required:
            if key not in fields:
                raise ValueError(f"mahony filter requires a '{key}' attribute")
        deps = [fields["gyroscope"].string_value, fields["accelerometer"].string_value]
        return deps, []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        """Apply a new configuration to a running component.

        Resolves the gyroscope and accelerometer dependencies by name, reads gain and
        bias values from config attributes, and resets the filter state so the new
        parameters take effect immediately from a clean quaternion identity.
        """
        fields = config.attributes.fields

        gyro_name = fields["gyroscope"].string_value
        accel_name = fields["accelerometer"].string_value

        self._gyroscope = None
        self._accelerometer = None
        for dep_name, dep in dependencies.items():
            if dep_name.name == gyro_name:
                self._gyroscope = dep
            if dep_name.name == accel_name:
                self._accelerometer = dep

        self._kp = fields["kp"].number_value if "kp" in fields else _DEFAULT_KP
        self._ki = fields["ki"].number_value if "ki" in fields else _DEFAULT_KI

        def _parse_bias(key: str) -> List[float]:
            if key in fields:
                vals = fields[key].list_value.values
                return [v.number_value for v in vals]
            return [0.0, 0.0, 0.0]

        self._gyro_bias = _parse_bias("gyro_bias")
        self._accel_bias = _parse_bias("accel_bias")

        # Reset filter state on reconfigure
        self._q = [1.0, 0.0, 0.0, 0.0]
        self._int_fb = [0.0, 0.0, 0.0]
        self._last_update = None
        self._last_sensor_time = None

    # ------------------------------------------------------------------
    # Filter internals
    # ------------------------------------------------------------------

    def _mahony_update(self, gx: float, gy: float, gz: float,
                       ax: float, ay: float, az: float, dt: float) -> None:
        """Run one Mahony AHRS update step, mutating self._q in place.

        Algorithm (Mahony et al., 2008):
          1. Normalise the accelerometer vector to isolate the gravity direction.
          2. Compute the estimated gravity direction from the current quaternion.
          3. Take the cross product of estimated vs measured gravity to get the
             orientation error vector.
          4. Feed the error through PI feedback to correct the gyroscope rates.
          5. Integrate the corrected rates to advance the quaternion by dt seconds.
          6. Re-normalise the quaternion to prevent numerical drift.

        Args:
            gx, gy, gz: Bias-corrected gyroscope rates in rad/s.
            ax, ay, az: Bias-corrected accelerometer readings in m/s².
                        The magnitude is normalised internally so only direction matters.
            dt:         Time step in seconds since the last update.
        """
        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm == 0.0:
            LOGGER.warning("Accelerometer magnitude is zero; skipping update step")
            return
        ax /= norm
        ay /= norm
        az /= norm

        q0, q1, q2, q3 = self._q

        # Estimated gravity direction from current quaternion
        vx = 2.0 * (q1 * q3 - q0 * q2)
        vy = 2.0 * (q0 * q1 + q2 * q3)
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3

        # Cross-product error between estimated and measured gravity
        ex = ay * vz - az * vy
        ey = az * vx - ax * vz
        ez = ax * vy - ay * vx

        # Integral feedback
        if self._ki > 0.0:
            self._int_fb[0] += self._ki * ex * dt
            self._int_fb[1] += self._ki * ey * dt
            self._int_fb[2] += self._ki * ez * dt
            gx += self._int_fb[0]
            gy += self._int_fb[1]
            gz += self._int_fb[2]

        # Proportional feedback
        gx += self._kp * ex
        gy += self._kp * ey
        gz += self._kp * ez

        # Integrate quaternion rate (half-angle)
        gx *= 0.5 * dt
        gy *= 0.5 * dt
        gz *= 0.5 * dt

        new_q = [
            q0 + (-q1 * gx - q2 * gy - q3 * gz),
            q1 + (q0 * gx + q2 * gz - q3 * gy),
            q2 + (q0 * gy - q1 * gz + q3 * gx),
            q3 + (q0 * gz + q1 * gy - q2 * gx),
        ]

        norm = math.sqrt(sum(v * v for v in new_q))
        self._q = [v / norm for v in new_q]

    async def _ensure_updated(self) -> None:
        """Fetch sensor readings and advance the filter, unless the cache is still fresh.

        Multiple public API methods (get_orientation, get_angular_velocity, etc.) may be
        called in rapid succession within a single control loop tick. Without caching,
        each call would fetch new sensor readings and run an independent filter step,
        producing inconsistent results from slightly different timestamps. This method
        skips the update if the last one ran within _CACHE_TTL seconds.
        """
        now = time.monotonic()
        if self._last_update is not None and (now - self._last_update) < _CACHE_TTL:
            return

        dt = (now - self._last_update) if self._last_update is not None else 0.01
        self._last_update = now

        av = await self._gyroscope.get_angular_velocity()
        la = await self._accelerometer.get_linear_acceleration()

        self._gx = av.x - self._gyro_bias[0]
        self._gy = av.y - self._gyro_bias[1]
        self._gz = av.z - self._gyro_bias[2]

        self._ax = la.x - self._accel_bias[0]
        self._ay = la.y - self._accel_bias[1]
        self._az = la.z - self._accel_bias[2]

        self._mahony_update(self._gx, self._gy, self._gz,
                            self._ax, self._ay, self._az, dt)

    def _quaternion_to_axis_angle(self) -> Tuple[float, float, float, float]:
        """Convert the current quaternion to a Viam axis-angle orientation.

        Viam represents orientation as a unit rotation axis (o_x, o_y, o_z) and a
        rotation angle theta in degrees. When the quaternion is the identity (no
        rotation), sin(half_angle) approaches zero and the axis is undefined; in that
        case the axis defaults to (0, 0, 1).

        Returns:
            (ox, oy, oz, theta_deg): unit axis vector and rotation angle in degrees.
        """
        q0, q1, q2, q3 = self._q
        # Clamp for numerical safety
        half_angle = math.acos(max(-1.0, min(1.0, q0)))
        theta = 2.0 * half_angle
        sin_half = math.sin(half_angle)
        if sin_half < 1e-10:
            return 0.0, 0.0, 1.0, 0.0
        ox = q1 / sin_half
        oy = q2 / sin_half
        oz = q3 / sin_half
        return ox, oy, oz, math.degrees(theta)

    # ------------------------------------------------------------------
    # MovementSensor interface
    # ------------------------------------------------------------------

    async def get_orientation(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Orientation:
        """Return the current filtered orientation as a Viam axis-angle.

        The orientation is relative to the identity pose at the time the filter was
        last reset (on startup or reconfigure). Repeated calls within _CACHE_TTL share
        the same filter state.
        """
        await self._ensure_updated()
        ox, oy, oz, theta = self._quaternion_to_axis_angle()
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_angular_velocity(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        """Return the most recent bias-corrected gyroscope reading in rad/s."""
        await self._ensure_updated()
        return Vector3(x=self._gx, y=self._gy, z=self._gz)

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        """Return the most recent bias-corrected accelerometer reading in m/s²."""
        await self._ensure_updated()
        return Vector3(x=self._ax, y=self._ay, z=self._az)

    async def get_linear_velocity(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        """Not supported — returns zero. The Mahony filter does not integrate velocity."""
        return Vector3(x=0.0, y=0.0, z=0.0)

    async def get_compass_heading(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> float:
        """Return the yaw angle as a compass bearing in degrees [0, 360).

        Derived from the quaternion's yaw component. Without a magnetometer this value
        will drift over time as gyroscope bias accumulates in the yaw axis.
        """
        await self._ensure_updated()
        q0, q1, q2, q3 = self._q
        yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2),
                         1.0 - 2.0 * (q2 * q2 + q3 * q3))
        return math.degrees(yaw) % 360.0

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        """Not supported — returns a zero position. The filter does not track location."""
        return GeoPoint(latitude=0.0, longitude=0.0), 0.0

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
        """Declare which MovementSensor capabilities this component supports."""
        return MovementSensor.Properties(
            linear_velocity_supported=False,
            angular_velocity_supported=True,
            orientation_supported=True,
            position_supported=False,
            compass_heading_supported=True,
            linear_acceleration_supported=True,
        )

    async def get_accuracy(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> GetAccuracyResponse:
        """Return an empty accuracy response.

        HDOP, VDOP, and fix quality are GPS-specific fields that do not apply to an
        IMU orientation filter and will show as NaN in the Viam Control tab.
        """
        return GetAccuracyResponse()


Registry.register_resource_creator(
    MovementSensor.API,
    MahonyFilter.MODEL,
    ResourceCreatorRegistration(MahonyFilter.new, MahonyFilter.validate_config),
)
