from types import SimpleNamespace

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import PULL_CLEAR_TIME, PULL_W_RISE, SetSpeedPull, longitudinal_source, \
  stock_cruise_accel, stock_overspeed_accel

T_IDXS = [10. * (i / 32) ** 2 for i in range(33)]  # like ModelConstants.T_IDXS
MPH = CV.MPH_TO_MS


def model(v_ego: float, plan_accel: float = 0., stop: bool = False):
  """a modelV2 planning a constant acceleration from v_ego"""
  speeds = [max(v_ego + plan_accel * t, 0.) for t in T_IDXS]
  return SimpleNamespace(velocity=SimpleNamespace(x=speeds, t=T_IDXS), action=SimpleNamespace(shouldStop=stop))


def run(pull: SetSpeedPull, seconds: float, a_e2e: float, v_ego: float, v_cruise: float, lead_d: float | None = None,
        plan_accel: float = 0., a_cruise: float = 2.0, stop: bool = False) -> list[float]:
  return [pull.update(a_e2e, a_cruise, v_ego, v_cruise, lead_d, model(v_ego, plan_accel, stop)) for _ in range(round(seconds / DT_MDL))]


def pulling(v_ego=40 * MPH, v_cruise=55 * MPH) -> SetSpeedPull:
  pull = SetSpeedPull()
  run(pull, PULL_CLEAR_TIME + 1. / PULL_W_RISE + 0.5, 0.1, v_ego, v_cruise)
  assert pull.w == 1.
  return pull


class TestSetSpeedPull:
  def test_stock_curve(self):
    assert stock_cruise_accel(55 * MPH, 55 * MPH) == 0.
    assert stock_cruise_accel(54.8 * MPH, 55 * MPH) == 0.
    assert 0. < stock_cruise_accel(54.5 * MPH, 55 * MPH) < 0.1  # fades in toward the set speed, no cutoff
    assert abs(stock_cruise_accel(53.5 * MPH, 55 * MPH) - 0.29) < 0.01
    assert abs(stock_cruise_accel(40 * MPH, 44 * MPH) - 0.43) < 0.01
    assert abs(stock_cruise_accel(34 * MPH, 55 * MPH) - 0.83) < 0.02  # capped by the speed
    assert abs(stock_cruise_accel(60 * MPH, 70 * MPH) - 0.56) < 0.02
    assert stock_cruise_accel(56 * MPH, 55 * MPH) == 0.

  def test_open_road_lifts_to_stock(self):
    pull = SetSpeedPull()
    v, vc = 40 * MPH, 55 * MPH
    assert set(run(pull, PULL_CLEAR_TIME - 0.1, 0.15, v, vc)) == {0.15}  # not before the road looked clear for a while
    out = run(pull, 1. / PULL_W_RISE + 0.5, 0.15, v, vc)
    assert abs(out[-1] - stock_cruise_accel(v, vc)) < 1e-6

  def test_builds_up_smoothly(self):
    v, vc = 30 * MPH, 55 * MPH
    outs = run(SetSpeedPull(), 6., 0.0, v, vc)
    assert max(np.diff(outs)) <= PULL_W_RISE * DT_MDL * stock_cruise_accel(v, vc) + 1e-6

  def test_small_model_dips_keep_it(self):
    # the model leaning on the brake a little, e.g. uphill, doesn't make it let go
    pull = pulling()
    out = run(pull, 3., -0.1, 40 * MPH, 55 * MPH, plan_accel=-0.05)
    assert min(out) > 0.4

  def test_lets_go_at_once(self):
    v, vc = 40 * MPH, 55 * MPH
    for a_e2e, plan_accel, stop in ((-0.6, 0., False), (-0.3, -1.5, False), (0.1, 0., True)):  # braking, a slowdown, a stop
      pull = pulling()
      assert run(pull, DT_MDL, a_e2e, v, vc, plan_accel=plan_accel, stop=stop) == [a_e2e]

  def test_lets_go_for_a_planned_slowdown(self):
    pull = pulling()
    out = run(pull, 1., 0.1, 40 * MPH, 55 * MPH, plan_accel=-0.5)  # the plan drops 2.5 m/s within 5 s
    assert all(b <= a + 1e-9 for a, b in zip(out, out[1:], strict=False))  # only ever toward the model's
    assert out[-1] == 0.1

  def test_waits_after_a_slowdown(self):
    pull = pulling()
    v, vc = 30 * MPH, 55 * MPH
    run(pull, 2., -0.3, v, vc, plan_accel=-0.6)  # slowing
    assert set(run(pull, PULL_CLEAR_TIME - 0.1, 0.05, v, vc)) == {0.05}  # clear, but not for long enough
    assert run(pull, 1., 0.05, v, vc)[-1] > 0.05

  def test_lead(self):
    v, vc = 40 * MPH, 55 * MPH
    assert run(pulling(), 1., 0.1, v, vc, lead_d=2.0 * v)[-1] == 0.1  # near: the MPC's to follow
    assert abs(run(pulling(), 1., 0.1, v, vc, lead_d=5.0 * v)[-1] - stock_cruise_accel(v, vc)) < 1e-6  # far

  def test_never_above_cruise(self):
    assert run(pulling(), 1., 0.0, 30 * MPH, 55 * MPH, a_cruise=0.3)[-1] == 0.3

  def test_never_lowers_the_model(self):
    pull = SetSpeedPull()
    for a_e2e in (1.2, 0.3, -0.2, -1.0):
      assert min(run(pull, 3., a_e2e, 30 * MPH, 55 * MPH)) >= a_e2e

  def test_glide_over_the_set_speed(self):
    vc = 45 * MPH
    assert SetSpeedPull.glide(-0.5, 46.5 * MPH, vc) == stock_overspeed_accel(46.5 * MPH, vc)  # 1.5 mph over: -0.10
    assert abs(SetSpeedPull.glide(-0.5, 46.5 * MPH, vc) + 0.10) < 1e-6
    assert abs(SetSpeedPull.glide(-0.5, 49 * MPH, vc) + 0.34) < 1e-6
    assert SetSpeedPull.glide(-0.5, 55 * MPH, vc) == -0.5  # far over: slows like stock and upstream
    assert SetSpeedPull.glide(-0.05, 50 * MPH, vc) == -0.05  # never harder than cruise itself asks
    assert SetSpeedPull.glide(0.3, 40 * MPH, vc) == 0.3  # under the set speed: untouched

  def test_longitudinal_source(self):
    assert longitudinal_source(0, True, 0.1, 0.1, 2.0, 2.0) == "lead"
    assert longitudinal_source(0, False, 0.1, 0.1, 2.0, 2.0) == "cruise"  # the MPC's own cruise
    assert longitudinal_source(1, False, 0.1, 0.1, -0.5, -0.5) == "cruise"
    assert longitudinal_source(1, False, 0.1, 0.1, -0.5, -0.1) == "glide"
    assert longitudinal_source(2, False, 0.1, 0.1, 2.0, 2.0) == "model"
    assert longitudinal_source(2, False, 0.1, 0.7, 2.0, 2.0) == "pull"
