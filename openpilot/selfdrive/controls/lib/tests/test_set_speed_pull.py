from types import SimpleNamespace

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import PULL_OPEN_ROAD_TIME, SetSpeedPull, longitudinal_source, stock_cruise_accel, \
  stock_overspeed_accel

T_IDXS = [10. * (i / 32) ** 2 for i in range(33)]  # like ModelConstants.T_IDXS


def model(v_ego: float, plan_accel: float = 0., stop: bool = False):
  """a modelV2 planning a constant acceleration from v_ego"""
  speeds = [max(v_ego + plan_accel * t, 0.) for t in T_IDXS]
  return SimpleNamespace(velocity=SimpleNamespace(x=speeds, t=T_IDXS), action=SimpleNamespace(shouldStop=stop))


def run(pull: SetSpeedPull, seconds: float, a_e2e: float, v_ego: float, v_cruise: float, lead: bool = False,
        plan_accel: float = 0., a_cruise: float = 2.0) -> float:
  out = a_e2e
  for _ in range(round(seconds / DT_MDL)):
    out = pull.update(a_e2e, a_cruise, v_ego, v_cruise, lead, model(v_ego, plan_accel))
  return out


class TestSetSpeedPull:
  def test_stock_curve(self):
    mph = CV.MPH_TO_MS
    assert stock_cruise_accel(44.5 * mph, 45 * mph) == 0.  # within a mph: cruise holds it
    assert abs(stock_cruise_accel(40 * mph, 44 * mph) - 0.43) < 0.01
    assert abs(stock_cruise_accel(34 * mph, 55 * mph) - 0.83) < 0.02  # capped by the speed
    assert abs(stock_cruise_accel(60 * mph, 70 * mph) - 0.56) < 0.02
    assert stock_cruise_accel(56 * mph, 55 * mph) == 0.

  def test_open_road_lifts_to_stock(self):
    pull = SetSpeedPull()
    v, vc = 40 * CV.MPH_TO_MS, 55 * CV.MPH_TO_MS
    assert run(pull, PULL_OPEN_ROAD_TIME - 0.2, 0.15, v, vc) == 0.15  # not before the road looked open for a while
    out = run(pull, 3., 0.15, v, vc)
    assert abs(out - stock_cruise_accel(v, vc)) < 1e-6

  def test_builds_up_smoothly(self):
    pull = SetSpeedPull()
    v, vc = 30 * CV.MPH_TO_MS, 55 * CV.MPH_TO_MS
    outs = [run(pull, DT_MDL, 0.0, v, vc) for _ in range(round(4. / DT_MDL))]
    assert max(np.diff(outs)) <= 1.0 * DT_MDL + 1e-6

  def test_model_slowdowns_stay_the_models(self):
    v, vc = 40 * CV.MPH_TO_MS, 55 * CV.MPH_TO_MS
    for a_e2e, plan_accel in ((-0.1, 0.), (-1.5, -1.5), (0.1, -0.5)):  # braking, a stop, a slowdown planned ahead
      pull = SetSpeedPull()
      run(pull, 3., 0.1, v, vc)  # pulling
      assert run(pull, DT_MDL, a_e2e, v, vc, plan_accel=plan_accel) == a_e2e

  def test_stop_flag(self):
    pull = SetSpeedPull()
    v, vc = 20 * CV.MPH_TO_MS, 45 * CV.MPH_TO_MS
    run(pull, 3., 0.1, v, vc)
    assert pull.update(0.1, 2.0, v, vc, False, model(v, stop=True)) == 0.1

  def test_lead(self):
    pull = SetSpeedPull()
    assert run(pull, 5., 0.1, 40 * CV.MPH_TO_MS, 55 * CV.MPH_TO_MS, lead=True) == 0.1

  def test_never_above_cruise(self):
    pull = SetSpeedPull()
    assert run(pull, 5., 0.0, 30 * CV.MPH_TO_MS, 55 * CV.MPH_TO_MS, a_cruise=0.3) == 0.3

  def test_never_lowers_the_model(self):
    pull = SetSpeedPull()
    assert run(pull, 5., 1.2, 30 * CV.MPH_TO_MS, 55 * CV.MPH_TO_MS) == 1.2

  def test_glide_over_the_set_speed(self):
    mph = CV.MPH_TO_MS
    vc = 45 * mph
    assert SetSpeedPull.glide(-0.5, 46.5 * mph, vc) == stock_overspeed_accel(46.5 * mph, vc)  # 1.5 mph over: -0.10
    assert abs(SetSpeedPull.glide(-0.5, 46.5 * mph, vc) + 0.10) < 1e-6
    assert abs(SetSpeedPull.glide(-0.5, 49 * mph, vc) + 0.34) < 1e-6
    assert SetSpeedPull.glide(-0.5, 55 * mph, vc) == -0.5  # far over: slows like stock and upstream
    assert SetSpeedPull.glide(-0.05, 50 * mph, vc) == -0.05  # never harder than cruise itself asks
    assert SetSpeedPull.glide(0.3, 40 * mph, vc) == 0.3  # under the set speed: untouched

  def test_longitudinal_source(self):
    assert longitudinal_source(0, True, 0.1, 0.1, 2.0, 2.0) == "lead"
    assert longitudinal_source(0, False, 0.1, 0.1, 2.0, 2.0) == "cruise"  # the MPC's own cruise
    assert longitudinal_source(1, False, 0.1, 0.1, -0.5, -0.5) == "cruise"
    assert longitudinal_source(1, False, 0.1, 0.1, -0.5, -0.1) == "glide"
    assert longitudinal_source(2, False, 0.1, 0.1, 2.0, 2.0) == "model"
    assert longitudinal_source(2, False, 0.1, 0.7, 2.0, 2.0) == "pull"
