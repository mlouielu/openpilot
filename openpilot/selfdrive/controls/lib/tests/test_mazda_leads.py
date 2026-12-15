import itertools
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import CLOSING_FLOOR, CLOSING_RATE_DOWN, CUTIN_FLOOR, CUTIN_FLOOR_RATE, LEAD_AWAY_SPEED, \
  LeadView, ClosingGlide, CutInSoftening, GapDeadband, LeadSpeedFilter as _LSF, NewLead, StoppedLeadMemory, lead_braking, LeadSmoothing, \
  LeadSpeedFilter, LeadApproach, OutputSmoother, LEAD_STOP_GAP, PLAN_BRAKE_GENTLE, PLAN_BRAKE_STANDARD, \
  MODEL_PULL_OVER, NET_GLIDE, NET_NEW_LEAD, NET_RATE_UP, SafetyNet, bend_entry_floor, bend_floor, curve_accel, curve_exit_accel, \
  model_pull, mpc_headway, \
  stock_cruise_accel, CURVE_LAT_BP, CURVE_LAT_V

MPH = CV.MPH_TO_MS
NO_LEAD = SimpleNamespace(present=False, dRel=0., vLead=0., aLeadK=0.)


def lead(d: float, v: float, a: float = 0.):
  return SimpleNamespace(present=True, dRel=d, vLead=v, aLeadK=a)


class TestCutInSoftening:
  def follow(self, soft: CutInSoftening, d: float, v_lead: float, seconds: float = 3.) -> None:
    for _ in range(round(seconds / DT_MDL)):
      soft.update(0., True, v_lead, lead(d, v_lead))

  def test_pulling_away_lets_go(self):
    soft = CutInSoftening()
    self.follow(soft, 60., 25.)
    v = 25.
    out = soft.update(-0.8, True, v, lead(35., v + 2.))  # cut in at 1.4 s, pulling away
    assert abs(out - CUTIN_FLOOR) < 1e-9

  def test_braking_builds_up(self):
    soft = CutInSoftening()
    self.follow(soft, 60., 25.)
    v = 25.
    outs = [soft.update(-1.5, True, v, lead(36. - i * DT_MDL, v - 1.)) for i in range(round(1. / DT_MDL))]  # closing 1 m/s
    assert abs(outs[0] - CUTIN_FLOOR) < 1e-9
    assert abs(outs[-1] - (CUTIN_FLOOR - CUTIN_FLOOR_RATE * (len(outs) - 1) * DT_MDL)) < 1e-6
    assert all(b <= a + 1e-9 for a, b in itertools.pairwise(outs))

  def test_pulling_away_holds_on(self):
    soft = CutInSoftening()
    self.follow(soft, 60., 25.)
    v = 25.
    outs = [soft.update(-0.7, True, v, lead(35. + i * DT_MDL, v + 1.)) for i in range(round(4. / DT_MDL))]
    assert max(abs(o - CUTIN_FLOOR) for o in outs) < 1e-9  # still -0.15 after 4 s, the gap opening

  def test_close_or_fast_brakes_at_once(self):
    v = 25.
    for d, v_lead in ((10., v - 1.), (40., v - 12.)):  # 0.4 s behind; 3.3 s to collision
      soft = CutInSoftening()
      self.follow(soft, 60., 25.)
      assert soft.update(-2.0, True, v, lead(d, v_lead)) == -2.0

  def test_softened_only_with_time_to_spare(self):
    v = 25.
    outs = []
    for ttc in (7., 10., 14.):  # 35 m ahead, 1.4 s
      soft = CutInSoftening()
      self.follow(soft, 60., 25.)
      outs.append(soft.update(-2.0, True, v, lead(35., v - 35. / ttc)))
    assert outs[0] == -2.0  # under 8 s: as the MPC asks
    assert CUTIN_FLOOR > outs[1] > -2.0  # partly
    assert abs(outs[2] - CUTIN_FLOOR) < 1e-9  # over 12 s: all

  def test_same_lead_is_left_alone(self):
    soft = CutInSoftening()
    self.follow(soft, 30., 20.)
    for _ in range(round(10. / DT_MDL)):
      soft.update(0., True, 20., lead(30., 20.))
    assert soft.update(-1.0, True, 20., lead(29.5, 18.)) == -1.0

  def test_flicker_is_the_same_lead(self):
    soft = CutInSoftening()
    self.follow(soft, 30., 20., seconds=10.)
    for _ in range(round(0.5 / DT_MDL)):
      soft.update(0., False, 20., NO_LEAD)
    assert soft.update(-1.0, True, 20., lead(29., 18.)) == -1.0  # back after 0.5 s: no softening

  def test_only_the_mpc_for_a_lead(self):
    soft = CutInSoftening()
    self.follow(soft, 60., 25.)
    assert soft.update(-0.8, False, 25., lead(25., 27.)) == -0.8


class TestClosingGlide:
  def run(self, glide: ClosingGlide, seconds: float, v: float, d0: float, v_lead: float, a_now: float = 0.3) -> list:
    caps = []
    d = d0
    for _ in range(round(seconds / DT_MDL)):
      caps.append(glide.update(v, lead(d, v_lead), 1.4, a_now))
      d -= (v - v_lead) * DT_MDL
    return caps

  def test_glides_then_brakes_gently(self):
    v = 70 * MPH
    caps = self.run(ClosingGlide(), 8., v, 85., v - 4.)  # beyond the bar + 1 s, its room gone in ~11 s
    assert caps[0] is not None and caps[0] <= 0.3  # no more than the gas it had
    assert max(c for c in caps[40:]) <= 0.  # no gas once it's on
    assert CLOSING_FLOOR <= min(caps) < -0.1  # a gentle brake as the room runs out
    steps = [b - a for a, b in itertools.pairwise(caps)]
    assert min(steps) >= -CLOSING_RATE_DOWN * DT_MDL - 1e-9

  def test_not_in_town(self):
    v = 30 * MPH
    assert set(self.run(ClosingGlide(), 3., v, 50., v - 3.)) == {None}

  def test_not_for_a_lead_at_the_same_speed(self):
    v = 70 * MPH
    assert set(self.run(ClosingGlide(), 5., v, 60., v - 0.2)) == {None}

  def test_noisy_closing_doesnt_flap(self):
    glide = ClosingGlide()
    v = 70 * MPH
    caps = []
    for i in range(round(10. / DT_MDL)):
      noise = 1.2 if (i // 10) % 2 else -0.2  # the camera's lead speed jumping around a closing of 0.5 m/s
      caps.append(glide.update(v, lead(80., v - 0.5 - noise), 1.4, 0.3))
    on = [c is not None for c in caps]
    assert sum(a != b for a, b in itertools.pairwise(on)) <= 2

  def test_not_for_a_far_lead_at_about_our_speed(self):
    # 4 s ahead, the camera's estimate of its speed jumping from our own to 3 m/s slower: plenty of room
    glide = ClosingGlide()
    v = 55 * MPH
    caps = [glide.update(v, lead(4. * v, v - (3. if (i // 10) % 2 else 0.)), 1.4, 0.3) for i in range(round(20. / DT_MDL))]
    assert set(caps) == {None}

  def test_lets_go_gradually(self):
    glide = ClosingGlide()
    v = 70 * MPH
    self.run(glide, 6., v, 90., v - 3.)
    caps = self.run(glide, 6., v, 60., v + 1.)  # the lead speeds up
    released = [c for c in caps if c is not None]
    assert all(b >= a for a, b in itertools.pairwise(released))
    assert caps[-1] is None


class TestOutputSmoother:
  def steps(self, sm: OutputSmoother, a: float, v: float, seconds: float, emergency: bool = False) -> list:
    return [sm.update(a, v, emergency) for _ in range(round(seconds / DT_MDL))]

  def test_switch_to_more_gas_is_eased(self):
    sm = OutputSmoother()
    sm.reset(0.1)
    out = self.steps(sm, 0.6, 60 * MPH, 2.)
    assert max(b - a for a, b in itertools.pairwise([0.1, *out])) <= 0.6 * DT_MDL + 1e-9
    assert abs(out[-1] - 0.6) < 1e-9

  def test_launch_is_quicker(self):
    sm = OutputSmoother()
    sm.reset(0.)
    assert self.steps(sm, 1.5, 0.5, 0.5)[-1] > 0.9

  def test_gentle_slowing_is_eased(self):
    sm = OutputSmoother()
    sm.reset(0.4)
    out = self.steps(sm, -0.2, 60 * MPH, 1.)
    assert min(b - a for a, b in itertools.pairwise([0.4, *out])) >= -0.8 * DT_MDL - 1e-9

  def test_firm_braking_goes_through(self):
    sm = OutputSmoother()
    sm.reset(0.4)
    assert sm.update(-1.2, 60 * MPH) == -1.2
    sm.reset(0.4)
    out = self.steps(sm, -0.9, 60 * MPH, 0.4)
    assert out[-1] == -0.9  # faster as it gets firmer
    sm.reset(0.4)
    assert sm.update(-0.3, 60 * MPH, emergency=True) == -0.3


class TestLeadSmoothing:
  def test_noise_with_room_is_smoothed(self):
    sm = LeadSmoothing()
    v = 24.
    raw = [0.35 if (i // 40) % 2 else -0.05 for i in range(round(20. / DT_MDL))]  # +-0.2 every 2 s
    out = [sm.update(a, True, v, lead(2.5 * v, v), 1.4) for a in raw]
    assert max(out[100:]) - min(out[100:]) < 0.6 * (max(raw) - min(raw))

  def test_a_lead_pulling_away_isnt_smoothed_at_a_crawl(self):
    sm = LeadSmoothing()
    away = LeadView(lead(15., 4., 2.), 3., 2., 2.)  # filtered 3 m/s, the raw reading 4, speeding up at +2
    sm.update(0.2, True, 2., away, 2.2)
    assert sm.update(1.2, True, 2., away, 2.2) == 1.2
    at_speed = LeadView(lead(60., 22., 2.), 21., 20., 2.)
    sm.update(0.2, True, 20., at_speed, 2.2)
    assert sm.update(1.2, True, 20., at_speed, 2.2) < 1.2

  def test_near_the_bar_or_firm_goes_through(self):
    sm = LeadSmoothing()
    v = 24.
    sm.update(0.3, True, v, lead(2.5 * v, v), 1.4)
    assert sm.update(-0.1, True, v, lead(1.5 * v, v), 1.4) == -0.1  # inside the bar + 0.3 s
    sm.update(0.3, True, v, lead(2.5 * v, v), 1.4)
    assert sm.update(-0.6, True, v, lead(2.5 * v, v), 1.4) == -0.6  # firm braking
    assert sm.update(0.4, False, v, lead(2.5 * v, v), 1.4) == 0.4  # not the MPC's lead


class TestLeadSpeedFilter:
  def test_noise_is_filtered(self):
    f = LeadSpeedFilter()
    rng = np.random.default_rng(0)
    seen = [f.update(lead(50., 25. + rng.normal(0., 1.)), 25.).vLead for _ in range(round(20. / DT_MDL))]
    assert np.std(seen[40:]) < 0.35  # from 1 m/s

  def test_real_braking_comes_through(self):
    f = LeadSpeedFilter()
    for _ in range(round(5. / DT_MDL)):
      f.update(lead(50., 25.), 25.)
    out = [f.update(lead(50., 20.), 25.).vLead for _ in range(round(1. / DT_MDL))]
    assert out[-1] < 21.  # 5 m/s slower for a second: followed, not filtered out

  def test_a_lead_pulling_away_is_followed_at_a_crawl(self):
    def seen(v_ego, d):
      f = LeadSpeedFilter()
      f.update(lead(d, 1.), v_ego)
      out = None
      for k in range(round(1.5 / DT_MDL)):  # a green light: the lead goes at +2
        vl = 1. + 2. * (k + 1) * DT_MDL
        out = f.update(lead(d + vl, vl, 2.), v_ego).vLead
      return out, vl
    out, vl = seen(1., 10.)
    assert out > vl - 0.6  # within LEAD_SPEED_FAST_TAU's lag of +2
    out, vl = seen(LEAD_AWAY_SPEED + 1., 150.)  # far: not braking for it either
    assert out < vl - 1.  # at speed, the slow filter as before

  def test_new_lead_starts_from_its_own(self):
    f = LeadSpeedFilter()
    for _ in range(round(5. / DT_MDL)):
      f.update(lead(60., 25.), 25.)
    assert f.update(lead(30., 18.), 25.).vLead == 18.  # cut in 30 m nearer
    assert f.update(NO_LEAD, 25.) is NO_LEAD


class TestGapDeadband:
  def hold(self, db, a_mpc, gap_s, dv=0., v=24., tf=1.4, seconds=2.):
    d = (tf + gap_s) * v  # gap_s behind the lead beyond the bar's time
    return [db.update(a_mpc, True, v, lead(d, v + dv), tf) for _ in range(round(seconds / DT_MDL))]

  def test_holds_at_the_bar(self):
    db = GapDeadband()
    out = self.hold(db, 0.25, 0.2)  # the MPC answering noise where it settles, a little behind the bar
    assert abs(out[-1]) < 0.05

  def test_leaves_for_firm_braking(self):
    db = GapDeadband()
    self.hold(db, 0.1, 0.2)
    assert db.update(-0.6, True, 24., lead(1.6 * 24., 24.), 1.4) == -0.6  # at once, nothing held

  def test_leaves_when_the_gap_or_speed_is_off(self):
    db = GapDeadband()
    self.hold(db, 0.1, 0.2)
    assert self.hold(db, -0.3, -0.2, seconds=3.)[-1] == -0.3  # nearer than the bar (smoothed over a second): let go over a second
    db = GapDeadband()
    self.hold(db, 0.1, 0.2)
    out = self.hold(db, -0.3, 0.2, dv=-2., seconds=7.)  # the lead 2 m/s slower, for real: seen in a few seconds
    assert out[-1] == -0.3 and min(out) >= -0.3

  def test_noise_doesnt_flip_it(self):
    db = GapDeadband()
    rng = np.random.default_rng(0)
    self.hold(db, 0.1, 0.2)
    v = 24.
    d = (1.4 + 0.2) * v
    out = [db.update(0.1 * rng.normal(), True, v, lead(d, v + 1.2 * rng.normal()), 1.4) for _ in range(round(20. / DT_MDL))]
    assert max(abs(o) for o in out) < 0.15  # the camera's +-1.2 m/s: still holding

  def test_far_lead_isnt_followed_yet(self):
    db = GapDeadband()
    assert self.hold(db, 0.3, 1.5)[-1] == 0.3


class TestLeadBraking:
  def test_by_the_models_accel_or_by_closing(self):
    v = 25.
    assert not lead_braking(lead(50., v), v)
    assert lead_braking(lead(50., v, -1.5), v)  # the model sees it braking
    assert lead_braking(lead(50., v, -0.7), v)  # gently, for seconds, too
    assert not lead_braking(lead(50., v, -0.4), v)  # easing off
    assert lead_braking(lead(30., 0.), 15.)  # a stopped car 30 m ahead at 34 mph
    assert not lead_braking(lead(50., v, -1.5), 5.)  # 10 s ahead at 11 mph: not yet

  def test_the_noise_layers_let_go(self):
    v, tf = 24., 1.4
    db = GapDeadband()
    for _ in range(round(2. / DT_MDL)):
      db.update(0.1, True, v, lead((tf + 0.2) * v, v), tf)
    assert db.update(-0.3, True, v, lead((tf + 0.2) * v, v, -2.), tf) == -0.3  # at once
    soft = CutInSoftening()
    for _ in range(round(3. / DT_MDL)):
      soft.update(0., True, v, lead(60., v))
    assert soft.update(-1.0, True, v, lead(30., v - 1., -2.5)) == -1.0  # a cut-in braking: not softened


class TestNewLead:
  def test_noise_isnt_a_new_car(self):
    nl = NewLead()
    nl.update(60.)
    assert not nl.update(55.)  # 5 m at 60 m: the camera's noise
    assert nl.update(30.)  # half as near: another car


class TestStoppedLeadMemory:
  def test_no_gas_when_a_stopped_lead_flickers_out(self):
    mem = StoppedLeadMemory()
    assert mem.update(lead(6., 0.), 0.5) is None
    assert mem.update(NO_LEAD, 0.5) == 0.  # gone for a frame: no gas
    for _ in range(round(1.2 / DT_MDL)):
      cap = mem.update(NO_LEAD, 0.5)
    assert cap is None  # gone for good: the road is open
    assert mem.update(lead(40., 20.), 20.) is None
    assert mem.update(NO_LEAD, 20.) is None  # a moving lead far ahead: nothing to remember

  def test_no_gas_when_a_braking_lead_drops_out(self):
    mem = StoppedLeadMemory()
    assert mem.update(lead(30., 20., -2.), 20.) is None
    caps = [mem.update(NO_LEAD, 20.) for _ in range(round(2. / DT_MDL))]
    assert caps[round(1.4 / DT_MDL)] == 0.  # lost for 1.4 s: still no gas
    assert caps[-1] is None  # gone for good
    mem.update(lead(30., 20., -2.), 20.)
    assert mem.update(lead(30., 20.), 20.) is None and mem.update(NO_LEAD, 20.) is None  # seen steady again: forgotten


def model_stop(at: float):
  """a modelV2 whose plan stops at m ahead"""
  return SimpleNamespace(velocity=SimpleNamespace(x=[5., 0.]), position=SimpleNamespace(x=[0., at]))


NO_STOP = SimpleNamespace(velocity=SimpleNamespace(x=[5., 5.]), position=SimpleNamespace(x=[0., 50.]))


class TestLeadApproach:
  def drive(self, la, v, d, seconds=4., mode=PLAN_BRAKE_GENTLE, model=NO_STOP, v_lead=0., a_lead=0., t_follow=2.2):
    out = None
    for _ in range(round(seconds / DT_MDL)):
      out = la.update(v, lead(d, v_lead, a_lead), model, mode, out if out is not None else 0., t_follow)
    return out

  def test_holds_far_from_a_stopped_car(self):
    assert self.drive(LeadApproach(), 10., LEAD_STOP_GAP + 80.) == 0.  # 0.7 even over 70 m (1 s of closing off the 80): held

  def test_brakes_evenly_up_to_it(self):
    la = LeadApproach()
    self.drive(la, 10., LEAD_STOP_GAP + 80.)  # held
    assert self.drive(la, 10., LEAD_STOP_GAP + 50., seconds=1.6) < -0.9  # 1.25 even over 40 m a second on, past 1.1: braked
    assert abs(self.drive(la, 10., LEAD_STOP_GAP + 50.) + 1.0) < 0.05  # braking, it's 1.0 even a second on: held there (the test never closes in)
    assert self.drive(LeadApproach(), 10., LEAD_STOP_GAP + 50.) is None  # seen first with braking already needed: the MPC's

  def test_only_with_the_plan_brake_on(self):
    assert self.drive(LeadApproach(), 10., 90., mode=0) is None
    assert self.drive(LeadApproach(), 10., 90., mode=PLAN_BRAKE_STANDARD) == 0.

  def test_a_moving_lead_is_the_mpcs(self):
    assert self.drive(LeadApproach(), 10., 50., v_lead=10.) is None
    assert self.drive(LeadApproach(), 10., 50., v_lead=5.) is None
    assert self.drive(LeadApproach(), 10., 50., v_lead=2.5) is None

  def test_a_crawling_lead_is_held_up_to_then_braked_to_its_gap(self):
    la = LeadApproach()
    assert self.drive(la, 10., 60., v_lead=1.5) == 0.
    assert self.drive(la, 10., 50., v_lead=1.5) == 0.  # 8.5 m/s closing, the match point 7.8 m behind it, 33.7 m of room a second on: 1.07 even
    assert self.drive(la, 10., 35., v_lead=1.5) < -1.3  # 18.7 m of room: 1.93 even brings it on

  def test_a_braking_lead_is_the_mpcs(self):
    la = LeadApproach()
    self.drive(la, 10., LEAD_STOP_GAP + 80.)
    assert self.drive(la, 10., LEAD_STOP_GAP + 50.) < -0.9  # braking up to a car ...
    assert self.drive(la, 10., LEAD_STOP_GAP + 50., a_lead=-1., seconds=1.) is None  # ... that brakes too: the MPC's, at once
    assert self.drive(la, 10., LEAD_STOP_GAP + 50.) is None  # it stopped braking, but braking is needed already: still the MPC's
    assert self.drive(la, 10., LEAD_STOP_GAP + 80.) == 0.  # with room again, held

  def test_the_leads_noise_isnt_a_need(self):
    la = LeadApproach()
    out = 0.
    for k in range(round(4. / DT_MDL)):
      out = la.update(10., lead(LEAD_STOP_GAP + 80., 0., 1.5 if k % 2 else -1.5), NO_STOP, PLAN_BRAKE_GENTLE, out if out is not None else 0., 2.2)
    assert out == 0.

  def test_hands_back_and_comes_back(self):
    la = LeadApproach()
    self.drive(la, 10., LEAD_STOP_GAP + 80.)
    self.drive(la, 10., LEAD_STOP_GAP + 40.)
    assert self.drive(la, 13., LEAD_STOP_GAP + 37., seconds=0.1) is None  # 3.5 even: too late for it, the MPC's at once
    assert self.drive(la, 10., LEAD_STOP_GAP + 35.) is None  # 2.0 even a second on: still the MPC's
    assert self.drive(la, 10., LEAD_STOP_GAP + 60.) == 0.  # 1.0 even: this layer's again
    la = LeadApproach()
    out = self.drive(la, 2.5, 12.)  # held
    for d in np.linspace(12., LEAD_STOP_GAP + 1., 40):  # crawling up to it
      out = la.update(2.5, lead(d, 0.), NO_STOP, PLAN_BRAKE_GENTLE, out if out is not None else 0., 2.2)
    assert out < -1.3  # at a crawl it brakes on, however much it needs

  def test_holds_through_a_dropout(self):
    la = LeadApproach()
    self.drive(la, 10., LEAD_STOP_GAP + 80.)
    out = self.drive(la, 10., LEAD_STOP_GAP + 40.)
    assert la.update(10., NO_LEAD, NO_STOP, PLAN_BRAKE_GENTLE, out, 2.2) == out

  def test_eases_out(self):
    la = LeadApproach()
    self.drive(la, 10., LEAD_STOP_GAP + 80.)
    out = self.drive(la, 10., LEAD_STOP_GAP + 50.)
    assert out < -0.9
    out = self.drive(la, 10., 50., v_lead=10., seconds=1.)  # the car ahead drove off: released, eased up
    assert -1. <= out < 0.
    assert self.drive(la, 10., 50., v_lead=10., seconds=3.) is None

  def test_the_model_stopping_short_keeps_its_braking(self):
    la = LeadApproach()
    self.drive(la, 10., 90.)
    self.drive(la, 10., 50., model=model_stop(20.))
    assert la.model_short
    self.drive(la, 10., 50., model=model_stop(44.))
    assert not la.model_short


class TestLeadAccelFilter:
  def test_one_noisy_frame_isnt_braking(self):
    f = _LSF()
    for _ in range(round(3. / DT_MDL)):
      f.update(lead(50., 25.), 25.)
    view = f.update(lead(50., 25., -1.3), 25.)  # one frame
    assert not lead_braking(view, 25.)
    view = f.update(lead(50., 25., -3.), 25.)  # hard braking: at once
    assert lead_braking(view, 25.)



class TestSafetyNet:
  TF = 2.4

  @staticmethod
  def drive(net, a_mpc, v, ld, secs, mpc_lead=True):
    out = a_mpc
    for _ in range(round(secs / DT_MDL)):
      out = net.update(a_mpc, mpc_lead, v, ld, TestSafetyNet.TF)
    return out

  def test_passes_without_a_lead_or_a_lead_solution(self):
    net = SafetyNet()
    assert net.update(-1.5, True, 25., NO_LEAD, self.TF) == -1.5
    assert net.update(-1.5, False, 25., lead(90., 22.), self.TF) == -1.5  # the MPC's cruise or e2e solution
    assert not net.limited

  def test_full_in_the_safety_regime(self):
    v = 28.
    for ld in (lead(60., 20., -1.0), lead(60., 20.), lead(30., 28.), lead(50., 0.5)):  # braking; 7.5 s to collision; 1.07 s gap; stopped
      net = SafetyNet()
      assert self.drive(net, -2.0, v, ld, 2.) == -2.0
      assert not net.limited
    net = SafetyNet()
    assert self.drive(net, -0.6, 3., lead(8., 3.), 2.) == -0.6  # a crawl 8 m behind: the MPC's

  def test_inside_the_idm_gap_the_mpc_passes(self):
    net = SafetyNet()
    v, ld = 24., lead(60., 21.5)  # at the bar's gap (2.4 x 24 + 4 = 62 m) closing 2.5 m/s: the IDM gap is 89 m
    assert self.drive(net, -1.5, v, ld, 3.) == -1.5
    assert not net.limited
    net = SafetyNet()
    out = self.drive(net, -1.5, v, lead(100., 21.5), 3.)  # 11 m beyond it, 40 s to collision
    assert out == pytest.approx(-1.3 * 6.25 / (2 * 11.3), abs=0.02)  # -0.36
    assert net.limited

  def test_a_new_lead_gets_the_mpc_for_a_second(self):
    net = SafetyNet()
    v, ld = 31., lead(140., 28.5)  # 2.5 m/s slower, 4.5 s ahead at 70 mph: 56 s to collision, the IDM gap 113 m
    assert self.drive(net, -0.75, v, ld, NET_NEW_LEAD - DT_MDL) == -0.75
    assert self.drive(net, -0.75, v, ld, 1.) == NET_GLIDE  # then limited to a glide: matching its speed needs 0.12
    assert net.limited

  def test_limits_to_the_kinematic_need(self):
    net = SafetyNet()
    v, ld = 31., lead(200., 25.)  # 6 m/s slower, 200 m (33 s to collision): the IDM gap 163 m, 1.3 x 36 / (2 x 37.4) = 0.63
    out = self.drive(net, -1.5, v, ld, 3.)
    assert out == pytest.approx(-0.626, abs=0.02)
    assert net.limited
    assert self.drive(net, -0.3, v, ld, 0.5) == -0.3  # the MPC asking less passes
    assert not net.limited

  def test_follows_the_leads_own_deceleration(self):
    net = SafetyNet()
    v, ld = 20., lead(70., 19.8, -0.4)  # beyond the bar, closing slowly, the lead slowing at -0.4 (a jam's end, not braking)
    assert self.drive(net, -1.5, v, ld, 10.) == pytest.approx(-0.4, abs=0.02)  # the lead's -0.4, not the glide's -0.3
    net = SafetyNet()
    self.drive(net, -1.5, v, lead(70., 19.8), 3.)
    assert self.drive(net, -1.5, v, ld, 0.4) == NET_GLIDE  # a few frames of it: the camera's noise

  def test_the_margin_grows_toward_the_gate(self):
    net = SafetyNet()
    v, ld = 10., lead(60., 6.)  # 22 mph, 15 s to collision: margin 2.65, room 13.9 m past the IDM gap: 2.65 x 16 / 27.8 = 1.5
    assert self.drive(net, -2.5, v, ld, 3.) == pytest.approx(-1.525, abs=0.05)
    net = SafetyNet()
    assert self.drive(net, -2.5, v, lead(44., 6.), 3.) == pytest.approx(-2.5)  # 11 s: inside the IDM gap, all of it
    net = SafetyNet()
    assert self.drive(net, -2.5, 31., lead(100., 25.), 3.) == pytest.approx(-2.5)  # 70 mph, 16.7 s: the IDM gap (163 m) opens first

  def test_eases_up_out_of_the_full_regime_and_drops_at_once(self):
    net = SafetyNet()
    v = 28.
    self.drive(net, -1.5, v, lead(30., 28.), 2.)  # 1.07 s gap: full
    out = net.update(-1.5, True, v, lead(90., 27.), self.TF)  # the gap opens (a lane change): limited, from -1.5 up
    assert out == pytest.approx(-1.5 + NET_RATE_UP * DT_MDL)
    assert self.drive(net, -1.5, v, lead(90., 27.), 3.) == NET_GLIDE  # eased up to the glide
    net.closing.x = 2.  # the lead slows: the IDM gap grows past it, the MPC's at once
    assert net.update(-1.5, True, v, lead(90., 26.), self.TF) == -1.5


class TestMpcHeadway:
  def test_grows_with_the_closing_on_a_car_driving_ahead(self):
    assert mpc_headway(2.2, 0., 30.) == 2.2
    assert mpc_headway(2.2, -2., 30.) == 2.2  # pulling away: the bar's
    assert mpc_headway(2.2, 3., 30.) == pytest.approx(2.8)
    assert mpc_headway(2.2, 8., 25.) == pytest.approx(3.2)  # bounded
    assert mpc_headway(2.2, 13., 0.) == 2.2  # a stopped car: the lead approach's and the MPC's own
    assert mpc_headway(2.2, 10., 3.5) == pytest.approx(2.7)  # a crawl at 3.5 m/s: half


class TestModelPull:
  def test_never_over_the_set_speed(self):
    assert model_pull(0.8, 0.2, 10., 20.) == 0.2
    assert model_pull(0.8, -0.5, 25., 20.) == -0.5

  def test_fades_as_the_model_slows(self):
    assert model_pull(-0.3, 1.0, 10., 20.) == -0.3  # the glide to a light: nothing
    assert model_pull(-0.1, 1.0, 10., 20.) == pytest.approx(0.05)  # half the lift
    assert abs(model_pull(-0.01, 1.0, 10., 20.) - model_pull(0.01, 1.0, 10., 20.)) < 0.05  # no step at zero

  def test_none_when_the_models_plan_stops_or_slows(self):
    assert model_pull(0.0, 1.0, 10., 20., model=plan([10., 10., 11., 11.])) == pytest.approx(MODEL_PULL_OVER)  # an open road
    assert model_pull(0.0, 1.0, 10., 20., model=plan([10., 6., 0., 0.])) == 0.0  # a light ahead
    assert model_pull(0.0, 1.0, 10., 20., model=plan([10., 10., 10., 10.], stop=True)) == 0.0
    assert model_pull(0.0, 1.0, 10., 20., model=plan([10., 8., 7., 6.])) == 0.0  # the plan slowing 0.5 over 6 s: a closing car it sees
    assert model_pull(0.0, 1.0, 10., 20., model=plan([10., 9., 8., 8.])) == pytest.approx(0.3 * 0.27, abs=0.03)  # -0.33 over 6 s: fading

  def test_at_most_over_above_the_model(self):
    assert model_pull(0.1, 1.0, 10., 20.) == pytest.approx(0.1 + MODEL_PULL_OVER)
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(10., 10.)) == 0.1  # a lead 1 s ahead: the model follows it
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(26., 10.)) == 0.1  # at the bar's gap (2.2 s + 4 m), matched: none
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(31., 10.)) == pytest.approx(0.1 + MODEL_PULL_OVER * 0.5)  # half a second beyond
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(40., 10.)) == pytest.approx(0.1 + MODEL_PULL_OVER)  # a second beyond: the open road
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(35., 8.)) == 0.1  # closing 2 m/s, 17 s to collision, but inside the IDM gap (35 m): none
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(40., 6.)) == 0.1  # 4 s ahead but 10 s to collision: none
    assert model_pull(0.1, 1.0, 10., 20., lead=lead(60., 6.)) == pytest.approx(0.1 + MODEL_PULL_OVER * 0.5)  # 15 s: half


def plan(speeds, stop=False, lat=1.2, lat_now=0., lat_t=None):
  """a modelV2 whose plan runs through these speeds at 0, 3, 6 and 10 s, lat m/s^2 sideways at its slowest (or at lat_t s),
  lat_now at the car"""
  t = list(np.linspace(0., 10., 33))
  x = np.interp(t, [0., 3., 6., 10.], speeds)
  pos = list(np.cumsum(x * (t[1] - t[0])))
  at = int(np.argmin(x)) if lat_t is None else int(np.argmin(np.abs(np.array(t) - lat_t)))
  rate = [lat / max(x[at], 0.1) if k == at else 0. for k in range(len(t))]
  rate[0] = lat_now / max(x[0], 0.1)
  return SimpleNamespace(velocity=SimpleNamespace(t=t, x=list(x)), position=SimpleNamespace(x=pos), orientationRate=SimpleNamespace(z=rate, t=t),
                         action=SimpleNamespace(shouldStop=stop))


class TestBendFloor:
  V, V_SET, A_CRUISE = 8., 15., 1.0  # 18 mph in a corner, set 34: 1.2 sideways now is a bend the set speed couldn't hold
  LAT = float(np.interp(V, CURVE_LAT_BP, CURVE_LAT_V))  # the envelope's sideways accel at this speed
  CORNER = [8., 7., 8., 11.]  # the plan does not slow: 7 m/s in 3 s, back up by 6

  def floor(self, a_model, model, lead_d=None, a_cruise=A_CRUISE, v_set=V_SET):
    return bend_floor(a_model, a_cruise, self.V, v_set, model, lead_d)

  def test_into_a_bend_the_cap_is_the_floor_while_the_plan_brakes_for_it(self):
    v = 12.
    lat = float(np.interp(v, CURVE_LAT_BP, CURVE_LAT_V))
    m = plan([12., 9., 7., 7.], lat=lat)  # the plan slows to 7 m/s for a bend 55 m on that allows just that
    cap = curve_accel(v, m)
    assert cap is not None and -1.0 < cap < -0.6
    assert bend_entry_floor(v, m, cap, None) == cap
    assert bend_entry_floor(v, m, None, None) is None  # no bend the cap slows for
    assert bend_entry_floor(v, m, cap, 20.) is None  # a lead near: the model's and the MPC's
    assert bend_entry_floor(v, plan([12., 9., 7., 7.], lat=lat, stop=True), cap, None) is None
    assert bend_entry_floor(v, plan([12., 6., 1., 0.], lat=lat, lat_t=3.), cap, None) is None  # a stop in the bend
    before = plan([12., 7., 7., 7.], lat=lat, lat_t=8.)  # slowing to 7 m/s 28 m on, the bend only 60 m on: braking for something before it
    assert bend_entry_floor(v, before, curve_accel(v, before), None) is None
    queue = plan([12., 4., 3., 3.], lat=1.0)  # down to 3 m/s where the bend allows 5.4: a queue crawling in it, not the bend
    assert bend_entry_floor(v, queue, curve_accel(v, queue), None) is None

  def test_under_the_envelope_the_car_is_pulled_up_to_it(self):
    m = plan(self.CORNER, lat_now=1.2)  # 1.2 sideways at 7 m/s ahead: a 41 m bend 22 m on, over 9 m/s allowed
    assert curve_accel(self.V, m) is None
    out = curve_exit_accel(self.V, m)
    assert out > 0.2
    assert self.floor(-0.7, m) == pytest.approx(min(out, stock_cruise_accel(self.V, self.V_SET)))

  def test_at_the_envelope_the_speed_is_held(self):
    m = plan([8., 7.99, 8., 8.], lat=self.LAT, lat_now=self.LAT)  # the envelope's sideways at 8 m/s: the bend allows the speed now
    assert self.floor(-0.7, m) == pytest.approx(0., abs=0.01)
    assert self.floor(0.2, m) == 0.2  # the model asking more stands

  def test_over_the_envelope_the_floor_is_its_slowing(self):
    m = plan([8., 7.99, 8., 8.], lat=1.5 * self.LAT, lat_now=1.2)  # half again the envelope's sideways at 8 m/s 22 m on: 6.5 m/s allowed there
    out = curve_exit_accel(self.V, m)
    assert -0.6 < out < -0.2
    assert self.floor(-1.5, m) == pytest.approx(out)  # the model braking harder than the envelope: the envelope's
    assert self.floor(-0.3, m) == -0.3  # the model asking less stands

  def test_the_tightest_sideways_accel_leaves_less_for_the_pull(self):
    gentle = self.floor(-0.7, plan(self.CORNER, lat=0.6, lat_now=1.2), a_cruise=5., v_set=30.)  # a gentle bend ahead, 1.2 of 3.3 sideways now
    firm = self.floor(-0.7, plan(self.CORNER, lat=0.6, lat_now=0.98 * self.LAT), a_cruise=5., v_set=30.)  # nearly all of it sideways now: a fifth left
    assert 0. < firm < gentle
    assert self.floor(-0.7, plan(self.CORNER, lat_now=self.LAT)) == pytest.approx(0., abs=0.01)  # all of it sideways: none

  def test_never_over_the_set_speed_or_the_stock_pull(self):
    m = plan(self.CORNER, lat=0.6, lat_now=1.2)  # a gentle bend ahead: the envelope allows more than the stock pull
    assert curve_exit_accel(self.V, m) > stock_cruise_accel(self.V, self.V_SET)
    assert self.floor(-0.7, m) == pytest.approx(stock_cruise_accel(self.V, self.V_SET))
    assert self.floor(-0.7, m, a_cruise=0.1) == pytest.approx(0.1)

  def test_left_alone(self):
    bend = plan(self.CORNER, lat_now=1.2)
    assert self.floor(-0.7, plan([8., 6., 5., 5.], lat_now=1.2)) == -0.7  # the plan slows: braking for something real
    assert self.floor(-0.7, plan([8., 4., 0., 0.], lat_now=1.2)) == -0.7  # a stop
    assert self.floor(-0.7, plan(self.CORNER, stop=True, lat_now=1.2)) == -0.7
    assert self.floor(-0.7, plan(self.CORNER)) == -0.7  # straight under the car: the bend ahead is the model's to slow for
    assert self.floor(-0.7, bend, 15.) == -0.7  # a lead 1.9 s ahead
    assert self.floor(-0.7, bend, 30.) > 0.2  # 3.75 s ahead: open road
    short = SimpleNamespace(velocity=SimpleNamespace(t=[0., 5.], x=[8., 8.]), position=SimpleNamespace(x=[0., 40.]),
                            action=SimpleNamespace(shouldStop=False))  # no path
    assert self.floor(-0.7, short) == -0.7

  def test_the_bend_fades_in(self):
    faded = self.floor(-0.7, plan(self.CORNER, lat_now=0.6))  # the set speed would use three quarters of the envelope here
    assert -0.7 < faded < self.floor(-0.7, plan(self.CORNER, lat_now=1.2))
