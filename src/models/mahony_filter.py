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
    """Movement sensor that fuses gyroscope and accelerometer data using the Mahony AHRS filter.

    Required config attributes:
      gyroscope    (str): name of a movement sensor component that provides angular velocity
      accelerometer (str): name of a movement sensor component that provides linear acceleration

    Optional config attributes:
      kp           (float): proportional gain            (default: 2.0)
      ki           (float): integral gain                (default: 0.005)
      gyro_bias    (list):  [x, y, z] bias in rad/s     (default: [0, 0, 0])
      accel_bias   (list):  [x, y, z] bias in m/s²      (default: [0, 0, 0])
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
        sensor = cls(config.name)
        sensor.reconfigure(config, dependencies)
        return sensor

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        fields = config.attributes.fields
        required = ["gyroscope", "accelerometer"]
        for key in required:
            if key not in fields:
                raise ValueError(f"mahony filter requires a '{key}' attribute")
        deps = [fields["gyroscope"].string_value, fields["accelerometer"].string_value]
        return deps, []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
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
        """Run one Mahony AHRS update step, updating self._q in place."""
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
        """Fetch sensors and run the filter update, unless data is fresh enough."""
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
        """Convert quaternion to Viam axis-angle orientation (ox, oy, oz, theta_deg)."""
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
        await self._ensure_updated()
        ox, oy, oz, theta = self._quaternion_to_axis_angle()
        return Orientation(o_x=ox, o_y=oy, o_z=oz, theta=theta)

    async def get_angular_velocity(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        await self._ensure_updated()
        return Vector3(x=self._gx, y=self._gy, z=self._gz)

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        await self._ensure_updated()
        return Vector3(x=self._ax, y=self._ay, z=self._az)

    async def get_linear_velocity(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        return Vector3(x=0.0, y=0.0, z=0.0)

    async def get_compass_heading(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> float:
        await self._ensure_updated()
        q0, q1, q2, q3 = self._q
        yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2),
                         1.0 - 2.0 * (q2 * q2 + q3 * q3))
        return math.degrees(yaw) % 360.0

    async def get_position(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Tuple[GeoPoint, float]:
        return GeoPoint(latitude=0.0, longitude=0.0), 0.0

    async def get_properties(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> MovementSensor.Properties:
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
        return GetAccuracyResponse()


Registry.register_resource_creator(
    MovementSensor.API,
    MahonyFilter.MODEL,
    ResourceCreatorRegistration(MahonyFilter.new, MahonyFilter.validate_config),
)
