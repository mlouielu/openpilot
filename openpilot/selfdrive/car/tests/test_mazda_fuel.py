from opendbc.car.can_definitions import CanData
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.mazda_fuel import MazdaFuel, MAZDA_PT_BUS, MAZDA_TRIP_ECONOMY


def trip_frame(raw: int, src: int = MAZDA_PT_BUS) -> list[tuple[int, list[CanData]]]:
  return [(0, [CanData(MAZDA_TRIP_ECONOMY, bytes([0, 0, 0, 0, raw >> 8, raw & 0xFF, 0, 0]), src)])]


class TestMazdaFuel(OpenpilotTestCase):
  def test_trip_average(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update(trip_frame(977))  # 9.77 L/100km, the cluster showed 24.1 mpg
    assert abs(fuel.trip_avg_mpg - 24.1) < 0.05

  def test_no_average_after_a_reset(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update(trip_frame(977))
    fuel.update(trip_frame(0xfffe))
    assert fuel.trip_avg_mpg == 0.

  def test_other_bus_and_brands_ignored(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update(trip_frame(977, src=2))
    assert fuel.trip_avg_mpg == 0.
    toyota = MazdaFuel(car.CarParams(brand="toyota"))
    toyota.update(trip_frame(977))
    assert not toyota.enabled and toyota.trip_avg_mpg == 0.
