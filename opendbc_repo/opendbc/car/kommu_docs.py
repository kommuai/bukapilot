from dataclasses import dataclass, field

from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts


CUSTOM_CAR_PARTS = CarParts.common([CarHarness.custom])


@dataclass
class KommuCarDocs(CarDocs):
  variant: str = ""
  acc_low_speed: bool | None = None
  acc_speed_range: str | None = None
  acc_stop_and_go: bool | None = None
  lkc_torque: str | None = None
  lkc_speed_range: str | None = None
  max_steering_angle: str | None = None
  kommu_supported: bool = False
  car_parts: CarParts = field(default_factory=CUSTOM_CAR_PARTS)
