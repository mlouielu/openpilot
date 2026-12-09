from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.mici.onroad.fuel import FuelTracker, MPG_CAP, ML_PER_COUNT, instant_mpg, trip_a_mpg


class TestMazdaFuel(OpenpilotTestCase):
  def test_rate_and_trip_across_wraps(self):
    fuel = FuelTracker(window=5.)
    # 10 Hz, 4 fuel and 30 distance counts per message, starting just before both counters wrap
    for i in range(100):
      fuel.update(i * 0.1, (250 + 4 * i) % 256, (240 + 30 * i) % 256)
    assert abs(fuel.rate(9.9) - 40) < 1  # counts/s over the last 5 s
    assert fuel.trip_counts == 99 * 4
    assert abs(fuel.trip_m - 99 * 30 * 0.2) < 1e-6
    assert abs(fuel.trip_l - 99 * 4 * ML_PER_COUNT / 1e3) < 1e-9

  def test_counter_jumps_are_skipped(self):
    fuel = FuelTracker(window=5.)
    fuel.update(0., 10, 10)
    fuel.update(0.1, 200, 10)  # 190 counts in 0.1 s would be far over 60 L/h: a seek or glitch
    fuel.update(0.2, 202, 12)
    assert fuel.trip_counts == 2

  def test_unknown_counter(self):
    fuel = FuelTracker(window=5.)
    fuel.update(0., -1, -1)
    assert fuel.rate(0.) == 0. and fuel.trip_counts == 0

  def test_mpg(self):
    assert instant_mpg(0., 1.) is None  # stopped
    assert instant_mpg(20., 0.) == MPG_CAP  # coasting in fuel cut
    assert abs(instant_mpg(26.82, 3.785 * 2) - 30.) < 0.1  # 60 mph on 2 gal/h
    assert trip_a_mpg(0xfffe) is None and trip_a_mpg(-1) is None
    assert abs(trip_a_mpg(977) - 24.1) < 0.05
