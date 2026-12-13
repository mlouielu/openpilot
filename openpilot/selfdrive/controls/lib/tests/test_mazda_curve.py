import itertools
from types import SimpleNamespace

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import CURVE_FLOOR, CURVE_RATE_DOWN, SET_LOWERED_TIME, CurveLimit, SetSpeedLowered, \
  coast_accel, curve_accel, longitudinal_source

T_IDXS = [10. * (i / 32) ** 2 for i in range(33)]  # like ModelConstants.T_IDXS
MPH = CV.MPH_TO_MS


def path(v: float, radius: float | None, starts_in: float = 0.):
  """a modelV2 at a steady v: straight, then from starts_in s on a bend of radius m"""
  return SimpleNamespace(velocity=SimpleNamespace(x=[v] * len(T_IDXS), t=T_IDXS),
                         position=SimpleNamespace(x=[v * t for t in T_IDXS], t=T_IDXS),
                         orientationRate=SimpleNamespace(z=[(v / radius if radius and t >= starts_in else 0.) for t in T_IDXS]))


class TestSetSpeedLowered:
  def test_lowered_slows_until_near(self):
    sl = SetSpeedLowered()
    assert not sl.update(55 * MPH, 55 * MPH)
    assert sl.update(53 * MPH, 55 * MPH)  # SET- twice
    assert sl.update(53 * MPH, 54.5 * MPH)
    assert not sl.update(53 * MPH, 53.8 * MPH)  # within a mph: done

  def test_times_out(self):
    sl = SetSpeedLowered()
    sl.update(55 * MPH, 60 * MPH)
    sl.update(53 * MPH, 60 * MPH)
    for _ in range(round(SET_LOWERED_TIME / DT_MDL)):
      on = sl.update(53 * MPH, 60 * MPH)
    assert not on

  def test_coasts(self):
    assert abs(coast_accel(60 * MPH) + 0.25) < 1e-9  # highway: about the car's own coasting, without its brakes
    assert abs(coast_accel(20 * MPH) + 0.15) < 1e-9

  def test_raised_or_unchanged_isnt(self):
    sl = SetSpeedLowered()
    sl.update(50 * MPH, 52 * MPH)
    assert not sl.update(55 * MPH, 57 * MPH)
    assert not sl.update(55 * MPH, 57 * MPH)


class TestCurveLimit:
  def test_straight_or_gentle_isnt(self):
    v = 65 * MPH
    assert curve_accel(v, path(v, None)) is None
    assert curve_accel(v, path(v, 800.)) is None  # a highway curve: 1.1 m/s^2 sideways

  def test_ramp_ahead_slows_early(self):
    v = 55 * MPH
    a = curve_accel(v, path(v, 100., starts_in=5.))  # a 100 m ramp bend 120 m ahead: ~31 mph there
    assert a is not None and CURVE_FLOOR <= a < -0.5

  def test_cap_builds_up_smoothly(self):
    cl = CurveLimit()
    v = 55 * MPH
    caps = [cl.update(v, path(v, 100., starts_in=5.), 0.3) for _ in range(round(3. / DT_MDL))]
    assert caps[0] <= 0.3
    assert min(b - a for a, b in itertools.pairwise(caps)) >= -CURVE_RATE_DOWN * DT_MDL - 1e-9
    assert caps[-1] < -0.5

  def test_lets_go_after(self):
    cl = CurveLimit()
    v = 40 * MPH
    for _ in range(round(3. / DT_MDL)):
      cl.update(v, path(v, 80.), 0.)
    caps = [cl.update(v, path(v, None), 0.) for _ in range(round(10. / DT_MDL))]
    assert caps[-1] is None
    released = [c for c in caps if c is not None]
    assert np.all(np.diff(released) >= 0.)

  def test_source(self):
    assert longitudinal_source(3, False, 0., 0., 0., 0., ("curve",)) == "curve"
    assert longitudinal_source(4, False, 0., 0., 0., 0., ("closing", "curve")) == "curve"
    assert longitudinal_source(3, False, 0., 0., 0., 0.) == "closing"
