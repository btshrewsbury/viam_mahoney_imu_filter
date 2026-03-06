import asyncio

from viam.module.module import Module

from .models.fake_imu import FakeImu
from .models.mahony_filter import MahonyFilter


async def main():
    module = Module.from_args()
    module.add_model_from_registry(FakeImu.API, FakeImu.MODEL)
    module.add_model_from_registry(MahonyFilter.API, MahonyFilter.MODEL)
    await module.start()


asyncio.run(main())
