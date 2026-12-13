import itertools
from types import SimpleNamespace

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import BLEND_LAUNCH_V, CATCHUP_MAX, GRADE_OFFSET_INIT, PULL_CLEAR_TIME, PULL_W_RISE, CatchUp, \
  GradeEstimate, SetSpeedBlend, SetSpeedPull, longitudinal_source, stock_cruise_accel, stock_overspeed_accel

T_IDXS = [10. * (i / 32) ** 2 for i in range(33)]  # like ModelConstants.T_IDXS
MPH = CV.MPH_TO_MS


def model(v_ego: float, plan_accel: float = 0., stop: bool = False):
  """a modelV2 planning a constant acceleration from v_ego"""
  speeds = [max(v_ego + plan_accel * t, 0.) for t in T_IDXS]
  return SimpleNamespace(velocity=SimpleNamespace(x=speeds, t=T_IDXS), action=SimpleNamespace(shouldStop=stop))


def run(pull: SetSpeedPull, seconds: float, a_e2e: float, v_ego: float, v_cruise: float, lead_d: float | None = None,
        plan_accel: float = 0., a_cruise: float = 2.0, stop: bool = False) -> list[float]:
  return [pull.update(a_e2e, a_cruise, v_ego, v_cruise, lead_d, model(v_ego, plan_accel, stop)) for _ in range(round(seconds / DT_MDL))]


def run_model(pull: SetSpeedPull, seconds: float, a_e2e: float, v_ego: float, v_cruise: float, md) -> list[float]:
  return [pull.update(a_e2e, 2.0, v_ego, v_cruise, None, md) for _ in range(round(seconds / DT_MDL))]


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

  def test_curve_is_the_models(self):
    v, vc = 45 * MPH, 55 * MPH
    pull = pulling(v, vc)
    curve = model(v)
    curve.orientationRate = SimpleNamespace(z=[2.5 / v] * len(T_IDXS))  # 2.5 m/s^2 sideways
    out = [pull.update(0.2, 2.0, v, vc, None, curve) for _ in range(round(1. / DT_MDL))]
    assert out[-1] == 0.2  # the model's own, out of the curve too
    straight = model(v)
    straight.orientationRate = SimpleNamespace(z=[0.] * len(T_IDXS))
    assert set(run_model(pull, PULL_CLEAR_TIME - 0.1, 0.2, v, vc, straight)) == {0.2}  # not straight back after it

  def test_lets_go_at_once(self):
    v, vc = 40 * MPH, 55 * MPH
    for a_e2e, plan_accel, stop in ((-0.6, 0., False), (-0.3, -1.5, False), (0.1, 0., True)):  # braking, a slowdown, a stop
      pull = pulling()
      assert run(pull, DT_MDL, a_e2e, v, vc, plan_accel=plan_accel, stop=stop) == [a_e2e]

  def test_lets_go_for_a_planned_slowdown(self):
    pull = pulling()
    out = run(pull, 1., 0.1, 40 * MPH, 55 * MPH, plan_accel=-0.5)  # the plan drops 2.5 m/s within 5 s
    assert all(b <= a + 1e-9 for a, b in itertools.pairwise(out))  # only ever toward the model's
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
    assert abs(run(pulling(), 1., 0.1, v, vc, lead_d=6.0 * v)[-1] - stock_cruise_accel(v, vc)) < 1e-6  # far

  def test_never_above_cruise(self):
    assert run(pulling(), 1., 0.0, 30 * MPH, 55 * MPH, a_cruise=0.3)[-1] == 0.3

  def test_never_lowers_the_model(self):
    pull = SetSpeedPull()
    for a_e2e in (1.2, 0.3, -0.2, -1.0):
      assert min(run(pull, 3., a_e2e, 30 * MPH, 55 * MPH)) >= a_e2e

  def test_blend_drives_on_the_mpc_and_the_stock_curve(self):
    v, vc = 40 * MPH, 55 * MPH
    blend = SetSpeedBlend()
    out = [blend.update(0.05, 2.0, v, vc, 0.2, model(v)) for _ in range(round(6. / DT_MDL))]
    assert abs(out[0] - 0.05) < 1e-9  # from the model's request ...
    assert abs(out[-1] - 0.2) < 1e-6  # ... to the MPC's, nearer than the stock curve (a lead at the bar)
    assert abs(blend.update(0.05, 2.0, v, vc, 2.0, model(v)) - stock_cruise_accel(v, vc)) < 1e-6  # no lead: the stock curve
    assert abs(blend.update(0.6, 2.0, v, vc, 0.0, model(v))) < 1e-9  # the model's hanging back doesn't count, nor its gas

  def test_blend_pulls_away_as_the_model_asks(self):
    vc = 45 * MPH
    blend = SetSpeedBlend()
    assert abs(blend.update(2.1, 2.0, 2 * MPH, vc, 2.9, model(2 * MPH, 1.5), grade=-0.04) - BLEND_LAUNCH_V[0]) < 1e-9  # not stock's +0.40
    assert abs(blend.update(0.6, 2.0, 2 * MPH, vc, 2.9, model(2 * MPH, 0.6), grade=-0.04) - 0.6) < 1e-9  # no more than the model
    assert abs(blend.update(1.7, 2.0, 2 * MPH, vc, 0.3, model(2 * MPH, 1.5)) - 0.3) < 1e-9  # a lead's MPC still caps it
    assert abs(blend.update(1.7, 2.0, 35 * MPH, vc, 2.9, model(35 * MPH, 1.5)) - stock_cruise_accel(35 * MPH, vc)) < 1e-9  # then stock's

  def test_hill_caps_only_cruising(self):
    vc = 45 * MPH
    assert stock_cruise_accel(16 * MPH, vc, -0.046) > stock_cruise_accel(16 * MPH, vc) - 0.05  # picking up speed: about the flat's
    assert abs(stock_cruise_accel(40 * MPH, vc, -0.046) - 0.40) < 1e-6  # cruising: stock's p75 down a descent
    assert stock_cruise_accel(16 * MPH, vc, 0.06) == stock_cruise_accel(16 * MPH, vc)

  def test_blend_following_ignores_the_models_hang_back(self):
    v, vc = 50 * MPH, 55 * MPH
    blend = SetSpeedBlend()
    for _ in range(round(6. / DT_MDL)):
      blend.update(0.05, 2.0, v, vc, 0.1, model(v), following=True)
    hang_back = [blend.update(-0.25, 2.0, v, vc, 0.1, model(v, -0.25), following=True) for _ in range(round(3. / DT_MDL))]
    assert min(hang_back) > 0.09  # the MPC's, not the model's -0.25
    assert abs(blend.update(-0.7, 2.0, v, vc, 0.1, model(v, -0.7), following=True) + 0.7) < 1e-9  # firm braking counts

  def test_blend_leaves_slowdowns_to_the_model(self):
    v, vc = 40 * MPH, 55 * MPH
    for a_e2e, plan_accel, stop in ((-0.6, 0., False), (-0.3, -1.5, False), (0.1, 0., True)):
      blend = SetSpeedBlend()
      for _ in range(round(6. / DT_MDL)):
        blend.update(0.05, 2.0, v, vc, 0.3, model(v))
      assert abs(blend.update(a_e2e, 2.0, v, vc, 0.3, model(v, plan_accel, stop)) - min(a_e2e, 0.3)) < 1e-9
    blend = SetSpeedBlend()
    assert abs(blend.update(0.1, 2.0, v, vc, -1.0, model(v)) + 1.0) < 1e-9  # the MPC braking for a lead always counts

  def test_uphill_asks_less(self):
    v, vc = 45 * MPH, 60 * MPH
    flat = stock_cruise_accel(v, vc)
    assert stock_cruise_accel(v, vc, 0.01) == flat
    assert abs(stock_cruise_accel(57 * MPH, vc, 0.06) - 0.30) < 1e-6  # near the set speed: stock's median
    assert abs(stock_cruise_accel(v, vc, 0.06) - 0.45) < 1e-6  # 15 mph under: more
    assert 0.30 < stock_cruise_accel(53 * MPH, vc, 0.06) < 0.45
    assert stock_cruise_accel(v, vc, -0.01) == flat  # a gentle descent: as on the flat (steeper: test_downhill_asks_less)
    pull = pulling(v, vc)
    assert abs(pull.update(0.1, 2.0, v, vc, None, model(v), grade=0.056) - stock_cruise_accel(v, vc, 0.056)) < 1e-6
    assert pull.update(0.7, 2.0, v, vc, None, model(v), grade=0.056) == 0.7  # the model's own isn't capped

  def test_downhill_asks_less(self):
    v, vc = 40 * MPH, 60 * MPH
    assert stock_cruise_accel(v, vc, -0.01) == stock_cruise_accel(v, vc)  # a gentle slope: as on the flat
    assert abs(stock_cruise_accel(v, vc, -0.04) - 0.40) < 1e-9  # far under on a descent: stock's p75
    assert stock_cruise_accel(v, vc, -0.04, catch_up=0.3) <= 0.40 + 1e-9

  def test_grade_estimate(self):
    est = GradeEstimate()
    pitch = float(np.arcsin(GRADE_OFFSET_INIT + 0.05))  # 5% up, as the calibrated pitch reads it
    for _ in range(round(5. / DT_MDL)):
      grade = est.update(pitch, 20.)
    assert abs(grade - 0.05) < 0.005
    assert abs(est.update(None, 20.)) < grade  # no pitch: back toward flat
    for _ in range(round(3600. / DT_MDL)):  # an hour on a road reading 1% steeper: that's the offset
      est.update(float(np.arcsin(GRADE_OFFSET_INIT + 0.01)), 20.)
    assert abs(est.offset.x - (GRADE_OFFSET_INIT + 0.01)) < 0.002

  def test_glide_over_the_set_speed(self):
    vc = 45 * MPH
    assert SetSpeedPull.glide(-0.5, 46.5 * MPH, vc) == stock_overspeed_accel(46.5 * MPH, vc)  # 1.5 mph over: -0.10
    assert abs(SetSpeedPull.glide(-0.5, 46.5 * MPH, vc) + 0.10) < 1e-6
    assert abs(SetSpeedPull.glide(-0.5, 49 * MPH, vc) + 0.34) < 1e-6
    assert SetSpeedPull.glide(-0.5, 55 * MPH, vc) == -0.5  # far over: slows like stock and upstream
    assert SetSpeedPull.glide(-0.05, 50 * MPH, vc) == -0.05  # never harder than cruise itself asks
    assert SetSpeedPull.glide(0.3, 40 * MPH, vc) == 0.3  # under the set speed: untouched

  def test_glide_is_tighter_off_a_descent(self):
    vc = 55 * MPH
    assert SetSpeedPull.glide(-0.5, 56.5 * MPH, vc, grade=-0.03) == stock_overspeed_accel(56.5 * MPH, vc)  # downhill: stock's
    assert abs(SetSpeedPull.glide(-0.5, 56.25 * MPH, vc, grade=0.) - stock_overspeed_accel(57.5 * MPH, vc)) < 1e-9  # flat: double
    assert SetSpeedPull.glide(-0.5, 56.5 * MPH, vc, grade=0.) < SetSpeedPull.glide(-0.5, 56.5 * MPH, vc, grade=-0.03)

  def test_steep_descent_glides_firmer(self):
    vc = 55 * MPH
    stock = stock_overspeed_accel(57 * MPH, vc, -0.03)
    assert SetSpeedPull.glide(-0.5, 57 * MPH, vc, grade=-0.03) == stock  # a moderate descent: stock's
    assert abs(SetSpeedPull.glide(-0.5, 57 * MPH, vc, grade=-0.07) + 0.5) < 1e-6  # steep, 2 mph over: brakes
    assert SetSpeedPull.glide(-0.5, 56 * MPH, vc, grade=-0.07) < stock_overspeed_accel(56 * MPH, vc, -0.03)
    assert SetSpeedPull.glide(-0.5, 55.4 * MPH, vc, grade=-0.07) > -0.02  # just over: still glides


  def test_descent_lets_go_under_the_set_speed(self):
    vc = 55 * MPH
    assert stock_cruise_accel(54 * MPH, vc, -0.04) == 0.  # 1 mph under on a descent: gravity does the rest
    assert stock_cruise_accel(54 * MPH, vc, -0.01) == stock_cruise_accel(54 * MPH, vc) > 0.15  # a gentle slope: as on the flat
    assert stock_cruise_accel(50 * MPH, vc, -0.04) > 0.3  # far under: still pulls (to the downhill cap)

  def test_catch_up(self):
    cu = CatchUp()
    v, vc = 54 * MPH, 55 * MPH
    out = [cu.update(v, vc, True) for _ in range(round(4. / DT_MDL))]
    assert abs(out[-1] - 0.2) < 0.01  # 1 mph under for 4 s: 0.05 per s
    assert max(cu.update(v, vc, True) for _ in range(round(20. / DT_MDL))) == CATCHUP_MAX
    assert cu.update(v, vc, False) < CATCHUP_MAX  # a slowdown or a lead: it lets go
    for _ in range(round(3. / DT_MDL)):
      cu.update(55.5 * MPH, vc, True)
    assert cu.c == 0.  # over the set speed: gone
    assert abs(stock_cruise_accel(54 * MPH, vc, 0., catch_up=0.2) - stock_cruise_accel(54 * MPH, vc) - 0.2) < 1e-9
    assert stock_cruise_accel(54 * MPH, vc, 0.06, catch_up=0.3) <= 0.30 + 1e-9  # never past the uphill cap

  def test_longitudinal_source(self):
    assert longitudinal_source(0, True, 0.1, 0.1, 2.0, 2.0) == "lead"
    assert longitudinal_source(0, False, 0.1, 0.1, 2.0, 2.0) == "cruise"  # the MPC's own cruise
    assert longitudinal_source(1, False, 0.1, 0.1, -0.5, -0.5) == "cruise"
    assert longitudinal_source(1, False, 0.1, 0.1, -0.5, -0.1) == "glide"
    assert longitudinal_source(2, False, 0.1, 0.1, 2.0, 2.0) == "model"
    assert longitudinal_source(2, False, 0.1, 0.7, 2.0, 2.0) == "pull"
