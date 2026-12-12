from opendbc.car.can_definitions import CanData
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.mazda_fuel import MazdaFuel, MAZDA_COUNTERS, MAZDA_CRZ_BTNS, MAZDA_CRZ_CTRL, MAZDA_PT_BUS, MAZDA_TRIP_ECONOMY


def trip_frame(raw: int, src: int = MAZDA_PT_BUS) -> list[tuple[int, list[CanData]]]:
  return [(0, [CanData(MAZDA_TRIP_ECONOMY, bytes([0, 0, 0, 0, raw >> 8, raw & 0xFF, 0, 0]), src)])]


def counters_frame(distance: int, fuel: int) -> list[tuple[int, list[CanData]]]:
  return [(0, [CanData(MAZDA_COUNTERS, bytes([0, distance % 256, fuel % 256, 0, 0, 0, 0, 0]), MAZDA_PT_BUS)])]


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

  def test_drive_average(self):
    # 10000 distance counts (2 km) on 1000 fuel counts (199 mL) is 9.95 L/100km; both counters wrap on the way
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    for step in range(101):
      fuel.update(counters_frame(100 * step, 10 * step))
    assert abs(fuel.drive_m - 2000) < 1e-6
    assert abs(fuel.drive_avg_mpg - 235.215 / 9.95) < 0.01

  def test_no_drive_average_at_first(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update(counters_frame(0, 0))
    fuel.update(counters_frame(100, 10))  # 20 m
    assert fuel.drive_avg_mpg == 0.

  def test_other_bus_and_brands_ignored(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update(trip_frame(977, src=2))
    assert fuel.trip_avg_mpg == 0.
    toyota = MazdaFuel(car.CarParams(brand="toyota"))
    toyota.update(trip_frame(977))
    assert not toyota.enabled and toyota.trip_avg_mpg == 0.


# CRZ_BTNS and CRZ_CTRL frames from route 00000015--81ec58df2c at 58:04.9, a double press of distance+ at 4 bars
MORE_DOWN, MORE_UP = bytes.fromhex('40017fec00000000'), bytes.fromhex('0001fff400000000')
FARTHEST, THREE_BARS = bytes.fromhex('0922070000000000'), bytes.fromhex('09220b0000000000')


def frame(t: float, address: int, dat: bytes) -> list[tuple[int, list[CanData]]]:
  return [(int(t * 1e9), [CanData(address, dat, MAZDA_PT_BUS)])]


def presses(fuel: MazdaFuel, times: list[float], distance: bytes = FARTHEST) -> None:
  for t in times:
    fuel.update(frame(t - 0.01, MAZDA_CRZ_CTRL, distance))
    fuel.update(frame(t, MAZDA_CRZ_BTNS, MORE_DOWN))
    fuel.update(frame(t + 0.08, MAZDA_CRZ_BTNS, MORE_UP))


class TestMpgPeek(OpenpilotTestCase):
  def test_double_press_at_farthest(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    presses(fuel, [10.0, 10.19])  # as logged
    assert fuel.peek_count == 1

  def test_single_and_slow_presses(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    presses(fuel, [10.0, 11.0, 12.0])
    assert fuel.peek_count == 0

  def test_triple_press_counts_once(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    presses(fuel, [10.0, 10.2, 10.4])
    assert fuel.peek_count == 1

  def test_held_button_is_one_press(self):
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update(frame(9.99, MAZDA_CRZ_CTRL, FARTHEST))
    for i in range(10):
      fuel.update(frame(10 + i * 0.02, MAZDA_CRZ_BTNS, MORE_DOWN))
    assert fuel.peek_count == 0

  def test_own_crz_ctrl_under_openpilot_longitudinal(self):
    # once openpilot stands in for the radar, the distance setting comes from our own CRZ_CTRL as the panda echoes it
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    fuel.update([(int(9.99e9), [CanData(MAZDA_CRZ_CTRL, FARTHEST, MAZDA_PT_BUS + 128)])])
    fuel.update(frame(10.0, MAZDA_CRZ_BTNS, MORE_DOWN))
    fuel.update(frame(10.08, MAZDA_CRZ_BTNS, MORE_UP))
    fuel.update(frame(10.2, MAZDA_CRZ_BTNS, MORE_DOWN))
    fuel.update(frame(10.28, MAZDA_CRZ_BTNS, MORE_UP))
    assert fuel.peek_count == 1

  def test_not_at_farthest(self):
    # distance+ moves the car's following distance here, so it's not a gesture
    fuel = MazdaFuel(car.CarParams(brand="mazda"))
    presses(fuel, [10.0, 10.2], distance=THREE_BARS)
    assert fuel.peek_count == 0
