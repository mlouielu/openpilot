import itertools
from types import SimpleNamespace

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import CURVE_FLOOR, CURVE_PROFILE_FLOOR, CURVE_RATE_DOWN, FINAL_STOP_ACCEL, PLAN_BRAKE_FLOOR, \
  PLAN_BRAKE_GENTLE, PLAN_BRAKE_GLIDE_ACCEL, PLAN_BRAKE_EARLY, PLAN_BRAKE_LATE, PLAN_BRAKE_PROFILES, PLAN_BRAKE_RATE_DOWN, PLAN_BRAKE_RELEASE, \
  PLAN_BRAKE_STANDARD, SET_LOWERED_TIME, SLOW_HINT_PULL_HOLDOFF, SLOW_HINT_STOP_START, CurveLimit, PlanBrake, SetSpeedLowered, SlowHint, curve_accel, \
  FINAL_STOP_FIRMEST, PLAN_BRAKE_RATE_UP, STOP_AGAIN_ACCEL, TEST_CREEP_MAX, TEST_CREEP_SPEED, \
  TEST_LAUNCH_ACCEL, TEST_LAUNCH_MAX, TEST_LAUNCH_T, TEST_STOP_HOLD_ACCEL, \
  StopFlagHysteresis, final_stop_accel, longitudinal_source, path_lat_accel, plan_implied_accel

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

  def test_raised_or_unchanged_isnt(self):
    sl = SetSpeedLowered()
    sl.update(50 * MPH, 52 * MPH)
    assert not sl.update(55 * MPH, 57 * MPH)
    assert not sl.update(55 * MPH, 57 * MPH)


def settle_curve(cl, v, model, mode, seconds=5.):
  cap = None
  for _ in range(round(seconds / DT_MDL)):
    cap = cl.update(v, model, 0., mode)
  return cap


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

  def test_a_profile_glides_then_brakes(self):
    v = 35 * MPH  # a 25 m bend: 2.8 m/s^2 sideways allows 8.4 m/s there
    far, near = path(v, 25., starts_in=6.), path(v, 25., starts_in=2.5)  # 94 m off: even braking 0.9; 39 m: 2.2
    cl = CurveLimit()
    assert settle_curve(cl, v, far, PLAN_BRAKE_LATE) == PLAN_BRAKE_GLIDE_ACCEL  # under late's 1.3 start: gliding
    assert settle_curve(cl, v, near, PLAN_BRAKE_LATE) == CURVE_PROFILE_FLOOR  # over it: the need, down to the profile's floor
    assert np.isclose(settle_curve(cl, v, far, PLAN_BRAKE_LATE), curve_accel(v, far))  # braking on while the need is over 0.5
    assert np.isclose(settle_curve(CurveLimit(), v, far, PLAN_BRAKE_STANDARD), curve_accel(v, far))  # standard: even braking from far
    gentle = path(v, 70., starts_in=6.)  # a 70 m bend 94 m off: even braking 0.26, gentler than the glide
    assert np.isclose(settle_curve(CurveLimit(), v, gentle, PLAN_BRAKE_LATE), curve_accel(v, gentle))

  def test_source(self):
    assert longitudinal_source(3, False, 0., 0., 0., 0., ("curve",)) == "curve"
    assert longitudinal_source(4, False, 0., 0., 0., 0., ("closing", "curve")) == "curve"
    assert longitudinal_source(3, False, 0., 0., 0., 0.) == "closing"


def plan(v: float, v_end: float, over: float = 10.):
  """a modelV2 on a straight road, its speed falling steadily from v to v_end over over s, then held"""
  speeds = [max(v + (v_end - v) * min(t / over, 1.), 0.) for t in T_IDXS]
  positions = np.concatenate([[0.], np.cumsum((np.array(speeds[1:]) + speeds[:-1]) / 2 * np.diff(T_IDXS))])
  return SimpleNamespace(velocity=SimpleNamespace(x=speeds, t=T_IDXS), position=SimpleNamespace(x=list(positions), t=T_IDXS),
                         orientationRate=SimpleNamespace(z=[0.] * len(T_IDXS)))


STANDARD, GENTLE = PLAN_BRAKE_STANDARD, PLAN_BRAKE_GENTLE


def settle(pb, v, model, mode, seconds=5.):
  cap = None
  for _ in range(round(seconds / DT_MDL)):
    cap = pb.update(v, model, 0., mode)
  return cap


class TestPlanBrake:
  def test_implied_and_path(self):
    assert abs(plan_implied_accel(20., plan(20., 10.)) + 1.0) < 1e-6  # 10 m/s less in 10 s
    assert abs(plan_implied_accel(20., plan(20., 0., over=6.)) + 20. / 6.) < 0.1  # stopped in 6 s: the 6 s is firmer (between T_IDXS)
    assert path_lat_accel(plan(20., 20.)) == 0.
    assert abs(path_lat_accel(path(20., 100.)) - 4.) < 1e-6  # 20 m/s on a 100 m bend

  def test_a_gentle_slowdown_isnt(self):
    assert settle(PlanBrake(), 20., plan(20., 17.), STANDARD) is None  # 3 m/s less, still over half
    assert settle(PlanBrake(), 20., plan(20., 20.), STANDARD) is None

  def test_a_stop_ahead_brakes_by_the_plan(self):
    v = 20.
    assert abs(settle(PlanBrake(), v, plan(v, 9.), STANDARD) + 1.1) < 1e-6  # 11 m/s less in 10 s, the plan's -1.1
    assert settle(PlanBrake(), v, plan(v, 0., over=5.), STANDARD) == PLAN_BRAKE_FLOOR  # no harder than the floor

  def test_eases_in_and_out(self):
    pb, v, stop = PlanBrake(), 20., plan(20., 0.)
    caps = [pb.update(v, stop, 0., STANDARD) for _ in range(round(1. / DT_MDL))]
    assert min(np.diff(caps)) >= -PLAN_BRAKE_RATE_DOWN * DT_MDL - 1e-9  # eased in
    settle(pb, v, stop, STANDARD)
    cap = pb.update(v, plan(v, v), 0., STANDARD)  # the plan clears (a light turned green): let go gently
    assert cap is not None and cap > -2.
    assert settle(pb, v, plan(v, v), STANDARD) is None  # and gone once back up to the release
    assert PLAN_BRAKE_RELEASE > 0.

  def test_gentle_glides_while_the_stop_is_far(self):
    v = 12.
    assert settle(PlanBrake(), v, plan(v, 5.), GENTLE) == PLAN_BRAKE_GLIDE_ACCEL  # to 5 m/s 85 m on: 0.7 would do

  def test_gentle_brakes_evenly_to_where_the_plan_gets(self):
    pb, v = PlanBrake(), 12.
    assert abs(settle(pb, v, plan(v, 0.), GENTLE) + 1.2) < 0.05  # stopped 60 m on: 1.2 even, past gentle's 1.1
    assert abs(settle(pb, v, plan(v, 5.), GENTLE) + 0.7) < 0.05  # once braking, it keeps on
    assert abs(settle(PlanBrake(), v, plan(v, 0., over=3.), GENTLE) - PLAN_BRAKE_FLOOR) < 1e-9  # a near stop: all of it

  def test_profiles_start_braking_early_to_late(self):
    v, stop = 12., plan(12., 0.)  # 1.2 even
    _, share_bp, share_v = PLAN_BRAKE_PROFILES[PLAN_BRAKE_EARLY]
    assert abs(settle(PlanBrake(), v, stop, PLAN_BRAKE_EARLY) + np.interp(1.2, share_bp, share_v) * 1.2) < 0.05  # a share
    assert settle(PlanBrake(), v, stop, PLAN_BRAKE_LATE) == PLAN_BRAKE_GLIDE_ACCEL  # under late's 1.3: still gliding
    assert settle(PlanBrake(), v, plan(v, 0., over=8.), PLAN_BRAKE_LATE) < -1.3  # 1.5 even: braking

  def test_gentle_lets_go_when_the_plan_clears(self):
    pb, v = PlanBrake(), 12.
    settle(pb, v, plan(v, 5.), GENTLE)
    assert settle(pb, v, plan(v, v), GENTLE) is None
    assert pb.update(v, plan(v, 5.), 0., GENTLE) >= PLAN_BRAKE_GLIDE_ACCEL  # and glides first again

  def test_final_stop_brakes_on_to_the_hold(self):
    assert final_stop_accel(0.6, -0.3, plan(0.6, 0., over=1.)) == FINAL_STOP_ACCEL  # the model fading to -0.3 at 1.3 mph
    assert final_stop_accel(0.6, -0.2, plan(0.6, 0.4)) is None  # still rolling on in 2 s: a creep, not a stop
    assert final_stop_accel(2., -0.3, plan(2., 0., over=2.)) is None  # faster: the model's and the plan brake's
    assert final_stop_accel(0.3, 0.5, plan(0.3, 3.)) is None  # pulling away
    assert final_stop_accel(0., -0.1, plan(0., 0.)) is None  # at rest: the hold's

  def test_final_stop_doesnt_let_up_on_braking_under_way(self):
    stopping = plan(0.6, 0., over=1.)
    assert final_stop_accel(0.6, -0.3, stopping, -1.1) == FINAL_STOP_FIRMEST  # braked at -1.1: no firmer than the hold
    assert final_stop_accel(0.6, -0.3, stopping, -0.8) == -0.8  # carried
    assert final_stop_accel(0.6, -0.3, stopping, -0.2) == FINAL_STOP_ACCEL  # a gentle one is still braked on
    assert final_stop_accel(0.6, 0.2, stopping, -1.1) is None  # the model wants to go: nothing is held
    # followed down, the request never rises until rest
    a, v = -0.9, 0.9
    while v > 0.05:
      cap = final_stop_accel(v, -0.2, stopping, a)
      assert cap is not None and cap <= a
      a = min(cap, -0.2)
      v += a * 0.05

  def test_no_pull_during_a_glide_and_for_a_while_after(self):
    hint = SlowHint()
    assert not hint.pull_held_off("none")
    assert hint.pull_held_off("glide")
    assert all(hint.pull_held_off("none") for _ in range(round((SLOW_HINT_PULL_HOLDOFF - 0.5) / DT_MDL)))
    for _ in range(round(1. / DT_MDL)):
      hint.pull_held_off("none")
    assert not hint.pull_held_off("none")
    hint.pull_held_off("stop")  # a stop isn't a glide
    assert not hint.pull_held_off("none")

  def test_slow_hint_glides_or_stops(self):
    sh = SlowHint()
    caps = [sh.update("glide", 0.4) for _ in range(round(2. / DT_MDL))]
    assert min(np.diff(caps)) >= -PLAN_BRAKE_RATE_DOWN * DT_MDL - 1e-9 and caps[-1] == PLAN_BRAKE_GLIDE_ACCEL  # eased in
    stop = [sh.update("stop", 0.) for _ in range(round(10. / DT_MDL))]
    assert -SLOW_HINT_STOP_START - 0.4 < stop[round(1.5 / DT_MDL)] < -SLOW_HINT_STOP_START + 0.1  # from the start's braking ...
    assert stop[-1] == PLAN_BRAKE_FLOOR  # ... building to the floor
    cap = sh.update("none", 0.)
    assert cap is not None and cap > PLAN_BRAKE_FLOOR  # called off: let go gently
    for _ in range(round(5. / DT_MDL)):
      cap = sh.update("none", 0.)
    assert cap is None

  def test_a_test_stop_brakes_as_the_stop_holds_and_is_gone_at_once(self):
    sh, stop = SlowHint(), SlowHint()
    moving = [sh.update("testStop", 0., 10.) for _ in range(round(10. / DT_MDL))]
    assert moving == [stop.update("stop", 0.) for _ in range(round(10. / DT_MDL))]
    standing = [sh.update("testStop", 0., 0.2) for _ in range(round(4. / DT_MDL))]
    assert max(np.diff([moving[-1], *standing])) <= PLAN_BRAKE_RATE_UP * DT_MDL + 1e-9  # the braking eased off ...
    assert standing[-1] == TEST_STOP_HOLD_ACCEL  # ... to the request of a stop of the model's
    assert sh.update("none", TEST_STOP_HOLD_ACCEL, 0.2) is None  # called off standing: the model's from the first frame

  def test_a_test_launch_replays_the_models_launch_under_its_cap(self):
    sh = SlowHint()
    for _ in range(round(4. / DT_MDL)):
      assert sh.model_action("testStop") is None  # the model's own all through the stop
      sh.update("testStop", 0., 0.2)
    lead_in = round(-TEST_LAUNCH_T[0] / DT_MDL)
    replay = []
    for _ in range(round(6. / DT_MDL)):
      replay.append(sh.model_action("testLaunch"))
      assert sh.update("testLaunch", TEST_STOP_HOLD_ACCEL, 0.2) == TEST_LAUNCH_MAX  # the hold's cap gone, the launch's there
    accels, stops = [a for a, _ in replay], [stop for _, stop in replay]
    assert accels[0] == TEST_LAUNCH_ACCEL[0] and TEST_STOP_HOLD_ACCEL < accels[0] < 0.  # from about where the hold stood
    assert stops == [True] * lead_in + [False] * (len(replay) - lead_in)  # the flag drops once ...
    assert accels[lead_in] == TEST_LAUNCH_ACCEL[TEST_LAUNCH_T.index(0.)] and 0. < accels[lead_in] < 0.1  # ... the request barely positive, as the model's
    assert min(np.diff(accels)) >= 0. and max(np.diff(accels)) <= 0.61 * DT_MDL  # and rises as gently
    assert accels[-1] == TEST_LAUNCH_ACCEL[-1] > TEST_LAUNCH_MAX  # past the table its last value, the cap's to hold
    assert sh.model_action("none") is None and sh.update("none", TEST_LAUNCH_MAX, 2.) is None  # over: the model's at once
    assert sh.model_action("testLaunch") == (TEST_LAUNCH_ACCEL[0], True)  # another starts from the top

  def test_a_creep_holds_its_speed(self):
    sh, v = SlowHint(), 0.
    for _ in range(round(20. / DT_MDL)):
      cap = sh.update("testLaunch", 0., v, creep=True)
      assert abs(cap) <= TEST_CREEP_MAX
      v = max(v + cap * DT_MDL, 0.)  # a car that follows the cap
      assert v <= TEST_CREEP_SPEED + 1e-6  # first order: no overshoot
    assert TEST_CREEP_SPEED - 0.05 < v
    assert sh.update("testLaunch", 0., TEST_CREEP_SPEED + 2., creep=True) == -TEST_CREEP_MAX  # faster, down a slope: braked gently
    assert sh.update("testLaunch", 0., 0.) == TEST_LAUNCH_MAX
    assert sh.update("creep", 0., TEST_CREEP_SPEED) == 0.  # the hint alone is the creep
    for _ in range(round(5. / DT_MDL)):
      cap = sh.update("none", 0., TEST_CREEP_SPEED)
    assert cap is None  # let go, eased out

  def test_a_test_stop_called_off_moving_is_let_go_gently(self):
    sh = SlowHint()
    for _ in range(round(3. / DT_MDL)):
      sh.update("testStop", 0., 10.)
    cap = sh.update("none", 0., 9.)
    assert cap is not None and cap < -SLOW_HINT_STOP_START
    for _ in range(round(5. / DT_MDL)):
      cap = sh.update("none", 0., 9.)
    assert cap is None

  def test_not_at_a_crawl(self):
    assert settle(PlanBrake(), 2.5, plan(2.5, 0.), STANDARD) is None  # the model's own stop and the MPC's
    assert settle(PlanBrake(), 2.5, plan(2.5, 0.), GENTLE) is not None  # gentle brakes on to the end, ...
    assert settle(PlanBrake(), 0.8, plan(0.8, 0.), GENTLE) is None  # ... but for the last crawl


class TestStopFlagHysteresis:
  # the launch of route 9b, seg 3, +3.94 to +4.49 s, a plan frame each: (the model's stop flag, the plan's request)
  LAUNCH_9B = [(True, 0.083), (False, 0.097), (True, 0.107), (True, 0.117), (False, 0.127), (False, 0.135), (True, 0.142), (False, 0.149),
               (False, 0.154), (False, 0.160), (True, 0.163), (False, 0.173)]

  def held(self) -> StopFlagHysteresis:
    hyst = StopFlagHysteresis()
    assert all(hyst.update(True, TEST_STOP_HOLD_ACCEL) for _ in range(20))
    return hyst

  def test_the_flag_that_flipped_goes_once(self):
    hyst = self.held()
    flags = [hyst.update(stop, a) for stop, a in self.LAUNCH_9B]
    assert sum(not stop for stop, _ in self.LAUNCH_9B[1:]) < len(self.LAUNCH_9B) - 1  # upstream's flipped ...
    assert flags == [True] + [False] * (len(self.LAUNCH_9B) - 1)  # ... this one goes on upstream's first frame, and stays

  def test_going_is_upstreams_first_frame(self):
    hyst = self.held()
    assert hyst.update(True, 0.09)  # a request under the threshold isn't a go, whatever the band
    assert not hyst.update(False, -0.05)  # upstream says go: go, whatever the request

  def test_a_stop_again_once_the_request_is_under_the_band(self):
    hyst = self.held()
    hyst.update(False, 0.12)
    assert not hyst.update(True, STOP_AGAIN_ACCEL + 0.01)
    assert hyst.update(True, STOP_AGAIN_ACCEL - 0.01)
    assert hyst.update(True, STOP_AGAIN_ACCEL + 0.01)  # and stays one until upstream says go

  def test_moving_it_is_upstreams_flag(self):
    hyst = StopFlagHysteresis()
    for a in (-1.5, -0.5, 0., 0.5):
      assert not hyst.update(False, a)  # over 0.3 m/s upstream never flags a stop
    assert hyst.update(True, -0.5)  # braked to a standstill: a stop on upstream's first frame

  def test_chatter_under_the_band_passes(self):
    hyst = self.held()
    assert [hyst.update(stop, 0.) for stop in (False, True, False, True)] == [False, True, False, True]
