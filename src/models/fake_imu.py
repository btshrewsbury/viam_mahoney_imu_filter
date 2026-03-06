"""Fake IMU movement sensor for local testing.

Serves static, configurable angular velocity and linear acceleration values so
the Mahony filter can be exercised with known inputs without real hardware.

Config attributes (all optional):
  linear_acceleration  list [x, y, z]  m/s²    default: [0, 0, 9.81]  (gravity down)
  angular_velocity     list [x, y, z]  rad/s   default: [0, 0, 0]
"""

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


class FakeImu(MovementSensor):
    MODEL: ClassVar[Model] = Model(ModelFamily("viam-labs", "mahony-imu-filter"), "fake-imu")

    def __init__(self, name: str):
        super().__init__(name)
        self._linear_acceleration: List[float] = [0.0, 0.0, 9.81]
        self._angular_velocity: List[float] = [0.0, 0.0, 0.0]

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        sensor = cls(config.name)
        sensor.reconfigure(config, dependencies)
        return sensor

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        return [], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        fields = config.attributes.fields

        def _parse_vec(key: str, default: List[float]) -> List[float]:
            if key in fields:
                vals = fields[key].list_value.values
                return [v.number_value for v in vals]
            return default

        self._linear_acceleration = _parse_vec("linear_acceleration", [0.0, 0.0, 9.81])
        self._angular_velocity    = _parse_vec("angular_velocity",    [0.0, 0.0, 0.0])
        LOGGER.info(
            f"FakeImu '{self.name}' configured: "
            f"accel={self._linear_acceleration}, gyro={self._angular_velocity}"
        )

    async def get_linear_acceleration(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        a = self._linear_acceleration
        return Vector3(x=a[0], y=a[1], z=a[2])

    async def get_angular_velocity(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        g = self._angular_velocity
        return Vector3(x=g[0], y=g[1], z=g[2])

    async def get_orientation(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Orientation:
        return Orientation(o_x=0.0, o_y=0.0, o_z=1.0, theta=0.0)

    async def get_linear_velocity(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> Vector3:
        return Vector3(x=0.0, y=0.0, z=0.0)

    async def get_compass_heading(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> float:
        return 0.0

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
            orientation_supported=False,
            position_supported=False,
            compass_heading_supported=False,
            linear_acceleration_supported=True,
        )

    async def get_accuracy(
        self, *, extra: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None, **kwargs
    ) -> GetAccuracyResponse:
        return GetAccuracyResponse()


Registry.register_resource_creator(
    MovementSensor.API,
    FakeImu.MODEL,
    ResourceCreatorRegistration(FakeImu.new, FakeImu.validate_config),
)
