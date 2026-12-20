from typing import NamedTuple

import numpy as np
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL

PLAN_GATE = [-0.5, 1.0]  # m/s the plan runs ahead of holding the current speed: no boost at 0.5 behind, full boost at 1 ahead


def get_accel_boost(personality=log.LongitudinalPersonality.standard):
  # extra accel on top of the model's in m/s^2, and the extra fraction of the model's accel when speeding up
  if personality==log.LongitudinalPersonality.relaxed:
    return 0.1, 0.05
  elif personality==log.LongitudinalPersonality.standard:
    return 0.15, 0.1
  elif personality==log.LongitudinalPersonality.aggressive:
    return 0.3, 0.2
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class AccelBoost:
  def __init__(self, dt=DT_MDL):
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)  # smooths 1-3 frame blips in the plan
    self.bias_filter = FirstOrderFilter(0.0, 1.0, dt)  # the bias drops at once when the plan slows and comes back over ~1 s

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.0

  def update(self, sm, output_a_target_e2e, curve_offset):
    bias, gain = get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    # m/s the plan's average speed over the next 10 s (distance / time) runs ahead of the current speed
    plan_ahead = pos.x[-1] / pos.t[-1] - max(sm['carState'].vEgo, 1.0) if len(pos.x) else PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    gate = np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0]) if curve_offset == 0.0 else 0.0  # clear road ahead, none while slowing for a curve
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)  # drop at once when a slowdown shows up in the plan
    self.bias_filter.update(bias * gate)  # come back slowly once it clears

    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)  # boost gas only while the road ahead is clear, braking is left to the model
    return output_a_target_e2e + gas_boost + self.bias_filter.x


# Set-speed pull, the Mazda's. The model doesn't know the set speed and often holds well under it on an open road,
# and the planner takes the lowest of the MPC, cruise and the model. The model's request is blended toward what the
# CX-5's own MRCC asks for that far under the set speed at that speed (59 min of stock MRCC, no lead, no pedals):
#   request = model + w * max(stock - model, 0)
# The weight w moves smoothly instead of switching: it fades out as the model's plan slows, as the model brakes and
# for a near lead (the MPC follows leads either way), and after a slowdown it comes back only once the road has
# looked clear for a while. It lets go at once for a stop or hard braking. Every slowdown stays the model's.
# the stock MRCC's median ACCEL_CMD by how far under the set speed it is, faded to 0 at the set speed ...
PULL_GAP_BP = [x * CV.MPH_TO_MS for x in (0.3, 1.5, 2.5, 4., 6.5, 10., 16., 30.)]
PULL_GAP_V = [0.0, 0.29, 0.37, 0.43, 0.53, 0.59, 0.78, 0.93]
# ... and no more than its p90 at that speed, more than 5 mph under
PULL_SPEED_BP = [x * CV.MPH_TO_MS for x in (10., 25., 35., 45., 55., 70.)]
PULL_SPEED_V = [1.46, 1.05, 0.83, 0.64, 0.57, 0.53]
PULL_SLOWDOWN_HORIZON = 5.  # s of the model's planned speed
PULL_PLAN_DROP_BP, PULL_PLAN_DROP_W = [0.7, 2.0], [1., 0.]  # m/s the plan slows within the horizon
PULL_LEAD_GAP_BP, PULL_LEAD_GAP_W = [3.5, 5.5], [0., 1.]  # s to the lead: gone before the model's ~3 s (follow_sim)
PULL_BRAKE_BP, PULL_BRAKE_W = [-0.4, -0.15], [0., 1.]  # m/s^2 the model asks for
PULL_HARD_DROP = 3.  # m/s planned slowdown, or
PULL_HARD_BRAKE = -0.5  # m/s^2 model request: let go at once
PULL_W_RISE, PULL_W_FALL = 0.4, 2.0  # how fast the weight may change, per s
PULL_SLOWDOWN_W = 0.5  # a plan or brake weight under this is a slowdown: the weight rises again only after ...
PULL_CLEAR_TIME = 1.5  # ... s without one
# a curve counts as a slowdown: the model slows the car into it and speeds it up out of it, and the pull lifting its
# request after the apex takes the exit too fast. By the sideways accel the model's path has within PULL_CURVE_HORIZON
PULL_CURVE_HORIZON = 3.  # s
PULL_CURVE_BP, PULL_CURVE_W = [1.0, 2.0], [1., 0.]  # m/s^2 sideways


# Over the set speed, e.g. on a descent, the stock MRCC lets the car glide 2 to 3 mph over before it slows it, and
# slows it the more the further over: its median ACCEL_CMD by how far over the set speed (same drives). Upstream
# cruise asks for its -0.5 floor from about 1 mph over, so it brakes on every descent
GLIDE_OVER_BP = [x * CV.MPH_TO_MS for x in (0.5, 1.5, 2.5, 4., 6.5)]
GLIDE_OVER_V = [-0.01, -0.10, -0.17, -0.34, -0.50]
# that tolerance is for descents: off them, on the flat or uphill, the speed carried over from one coasts on at 1-2 mph
# over, so there being over the set speed counts double: 1 mph over asks for stock's 2 mph
GLIDE_GRADE_BP, GLIDE_OVER_SCALE = [-0.02, -0.005], [1.0, 2.0]
# on a steep descent stock's request comes too late and too small: the car barely answers -0.1 to -0.25 there, and
# carried 3-5 mph over on 5-10% (drives 8, 9). Down a steep one it's firmer, -0.5 at 2 mph over
GLIDE_STEEP_GRADE_BP, GLIDE_STEEP_W = [-0.06, -0.03], [1.0, 0.0]
GLIDE_STEEP_BP = [x * CV.MPH_TO_MS for x in (0.5, 1.0, 2.0)]
GLIDE_STEEP_V = [-0.01, -0.2, -0.5]


def stock_overspeed_accel(v_ego: float, v_cruise: float, grade: float | None = None) -> float:
  """What the stock MRCC asks for this far over the set speed, on a descent; tighter off one, firmer down a steep one.
  None: stock's"""
  over = v_ego - v_cruise
  scale = 1.0 if grade is None else float(np.interp(grade, GLIDE_GRADE_BP, GLIDE_OVER_SCALE))
  stock = float(np.interp(over * scale, GLIDE_OVER_BP, GLIDE_OVER_V))
  if grade is None:
    return stock
  w = float(np.interp(grade, GLIDE_STEEP_GRADE_BP, GLIDE_STEEP_W))
  return stock + w * min(float(np.interp(over, GLIDE_STEEP_BP, GLIDE_STEEP_V)) - stock, 0.)


def stock_cruise_accel(v_ego: float, v_cruise: float, grade: float = 0., catch_up: float = 0.) -> float:
  """What the stock MRCC asks for this far under the set speed, at this speed and grade, plus the catch-up"""
  gap = v_cruise - v_ego
  pull_gap = gap - float(np.interp(grade, DOWNHILL_EARLY_GRADE_BP, DOWNHILL_EARLY_GAP))
  uphill = np.interp(gap, UPHILL_GAP_BP, [np.interp(grade, UPHILL_GRADE_BP, UPHILL_CAP_NEAR_V),
                                          np.interp(grade, UPHILL_GRADE_BP, UPHILL_CAP_FAR_V)])
  downhill = np.interp(grade, DOWNHILL_GRADE_BP, DOWNHILL_CAP_V)
  w = float(np.interp(v_ego, HILL_CAP_SPEED_BP, [0., 1.]))
  uphill, downhill = (HILL_CAP_NONE + w * (cap - HILL_CAP_NONE) for cap in (uphill, downhill))
  return min(float(np.interp(pull_gap, PULL_GAP_BP, PULL_GAP_V)) + catch_up, float(np.interp(v_ego, PULL_SPEED_BP, PULL_SPEED_V)),
             float(uphill), float(downhill))


# Catch-up, the Mazda's. Near the set speed the request grows with how far under it the car is, so up a hill, where
# the car needs more to hold its speed, it settles ~1 mph under (stock holds it, median +0.0 mph uphill). Under the
# set speed with no slowdown and no near lead, this builds up slowly on top, and lets go at the set speed
CATCHUP_KI = 0.05 / CV.MPH_TO_MS  # m/s^2 per s, per m/s under the set speed (0.05 per mph)
CATCHUP_MAX = 0.3  # m/s^2
CATCHUP_MIN_GAP = 0.2 * CV.MPH_TO_MS
CATCHUP_BLEED = 0.3  # m/s^3, letting go
CATCHUP_LEAD_GAP = 3.  # s, a lead nearer than this is the MPC's
CATCHUP_MIN_GRADE = 0.01  # only uphill: on the flat and downhill the pull, and gravity, close the gap


class CatchUp:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.c = 0.

  def reset(self):
    self.c = 0.

  def update(self, v_ego, v_cruise, active):
    gap = v_cruise - v_ego
    if active and gap > CATCHUP_MIN_GAP:
      self.c = min(self.c + CATCHUP_KI * gap * self.dt, CATCHUP_MAX)
    else:
      bleed = 2 * CATCHUP_BLEED if gap < 0. else CATCHUP_BLEED  # over the set speed: faster
      self.c = max(self.c - bleed * self.dt, 0.)
    return self.c


# Uphill the stock MRCC asks for less: its median ACCEL_CMD goes from +0.37 on the flat to +0.22-0.26 on 3-8% grades
# (3 h of stock MRCC), and the car, gaining little, keeps its gear at ~2000 rpm. Asking for the flat's on a hill holds
# a lower gear and revs to 3500+ before it shifts up. The set-speed pull and blend ask no more than this uphill:
# its median near the set speed, and more far under it, where stock asks for more too (~p75)
UPHILL_GRADE_BP = [0.015, 0.03, 0.045, 0.06]
UPHILL_CAP_NEAR_V = [3.0, 0.45, 0.35, 0.30]  # m/s^2, within 4 mph of the set speed
UPHILL_CAP_FAR_V = [3.0, 0.60, 0.50, 0.45]  # 10+ mph under it
UPHILL_GAP_BP = [4 * CV.MPH_TO_MS, 10 * CV.MPH_TO_MS]
# downhill gravity speeds the car up anyway: no more than stock's p75 on a -2 to -4% descent (+0.39-0.52)
DOWNHILL_GRADE_BP, DOWNHILL_CAP_V = [-0.03, -0.015], [0.40, 3.0]
# both are cruising's: picking up speed again at a crawl they held it back, +0.40-0.69 from 16 to 23 mph down 4.6%
# while the model asked +0.70-1.36 (route 34), so they fade in with the speed
HILL_CAP_SPEED_BP = [20 * CV.MPH_TO_MS, 35 * CV.MPH_TO_MS]
HILL_CAP_NONE = 3.0  # m/s^2
# and gravity carries the car on past the set speed: down a descent the pull lets go this much under it
DOWNHILL_EARLY_GRADE_BP, DOWNHILL_EARLY_GAP = [-0.03, -0.015], [1.0 * CV.MPH_TO_MS, 0.]

# The grade, from the calibrated pitch in carControl.orientationNED. It reads ~2.7% steeper than the road's, measured
# against the car's accelerometer over 8 routes (the camera's calibration isn't level with gravity); the offset is
# learned as the long-term mean pitch, roads averaging out flat over a while
GRADE_OFFSET_INIT = 0.027
GRADE_OFFSET_TAU = 1200.  # s
GRADE_OFFSET_LIMITS = (-0.03, 0.08)
GRADE_TAU = 1.  # s
GRADE_MIN_SPEED = 5.  # m/s


class GradeEstimate:
  def __init__(self, dt=DT_MDL):
    self.offset = FirstOrderFilter(GRADE_OFFSET_INIT, GRADE_OFFSET_TAU, dt)
    self.grade = FirstOrderFilter(0., GRADE_TAU, dt)

  def update(self, pitch: float | None, v_ego: float) -> float:
    """The road's grade, + uphill, 0 without a pitch"""
    if pitch is None:
      return self.grade.update(0.)
    slope = float(np.sin(pitch))
    if v_ego > GRADE_MIN_SPEED:
      self.offset.x = float(np.clip(self.offset.update(slope), *GRADE_OFFSET_LIMITS))
    return self.grade.update(slope - self.offset.x)


def planned_lat_accel(model) -> float:
  """m/s^2, the most sideways accel on the model's path within PULL_CURVE_HORIZON: yaw rate x speed"""
  rate = getattr(model, 'orientationRate', None)
  times = np.array(model.velocity.t)
  if rate is None or not len(times) or len(rate.z) != len(times) or len(model.velocity.x) != len(times):
    return 0.0
  near = times <= PULL_CURVE_HORIZON
  return float(np.max(np.abs(np.array(rate.z)[near] * np.array(model.velocity.x)[near])))


def planned_drop(v_ego: float, model) -> float:
  """m/s the model's plan slows within PULL_SLOWDOWN_HORIZON"""
  times = np.array(model.velocity.t)
  speeds = np.array(model.velocity.x)
  return v_ego - float(np.min(speeds[times <= PULL_SLOWDOWN_HORIZON])) if len(times) and len(times) == len(speeds) else 0.0


class SetSpeedPull:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.w = 0.0
    self.clear_time = 0.0

  def reset(self):
    self.w = 0.0
    self.clear_time = 0.0

  @staticmethod
  def glide(a_cruise, v_ego, v_cruise, grade=None):
    """The cruise request over the set speed, no harder than the stock MRCC's"""
    return max(a_cruise, stock_overspeed_accel(v_ego, v_cruise, grade)) if v_ego > v_cruise else a_cruise

  def _update_weight(self, output_a_target_e2e, v_ego, model, w_lead=1.0, drop_bp=PULL_PLAN_DROP_BP, brake_bp=PULL_BRAKE_BP):
    drop = planned_drop(v_ego, model)
    stop = model.action.shouldStop
    w_plan = float(np.interp(drop, drop_bp, PULL_PLAN_DROP_W))
    w_brake = float(np.interp(output_a_target_e2e, brake_bp, PULL_BRAKE_W))
    w_plan = min(w_plan, float(np.interp(planned_lat_accel(model), PULL_CURVE_BP, PULL_CURVE_W)))  # a curve: the model's

    self.clear_time = 0.0 if stop or min(w_plan, w_brake) < PULL_SLOWDOWN_W else self.clear_time + self.dt
    if stop or drop >= PULL_HARD_DROP or output_a_target_e2e <= PULL_HARD_BRAKE:
      self.w = 0.0
    else:
      rise = PULL_W_RISE * self.dt if self.clear_time >= PULL_CLEAR_TIME else 0.0
      self.w = float(np.clip(min(w_plan, w_brake, w_lead), self.w - PULL_W_FALL * self.dt, self.w + rise))

  def update(self, output_a_target_e2e, a_cruise, v_ego, v_cruise, lead_d, model, grade=0., catch_up=0.):
    """The model's request blended toward the stock MRCC's. lead_d: m to the lead, None for none"""
    w_lead = float(np.interp(lead_d / max(v_ego, 1.), PULL_LEAD_GAP_BP, PULL_LEAD_GAP_W)) if lead_d is not None else 1.0
    self._update_weight(output_a_target_e2e, v_ego, model, w_lead)
    target = min(a_cruise, stock_cruise_accel(v_ego, v_cruise, grade, catch_up))
    return output_a_target_e2e + self.w * max(target - output_a_target_e2e, 0.0)


BLEND_FOLLOW_DROP_BP = [2.0, 3.5]  # m/s the plan slows within 5 s, following
BLEND_FOLLOW_BRAKE_BP = [-0.8, -0.45]  # m/s^2 the model asks for, following
BLEND_FOLLOW_MARGIN = 0.3  # s over the bar's gap: following
# Pulling away from a stop, the stock curve (measured cruising; stock MRCC only creeps off a stop) and its downhill cap
# held the request at +0.40-0.8 while the model asked +1.3-1.8: 8 mph after 7 s (drives 11, 13), the car making
# +0.1-0.3 of +0.40 off a stop on a 3-4% descent. The driver averages +1.0 over the first 4 s (93 launches, drives
# 2-12). At a crawl blend lets the model's request through, up to this, faded out by the speed. +1.2 to 10 mph, out
# by 25, still felt slow (route 34): the car made +1.0-1.1 of it, the model asking +1.6-2.1, and +1.3-1.7 at 10-25 mph
# where the stock curve's +0.93 took over. +1.7 was too quick on narrow town streets, and +1.5 the middle ground
BLEND_LAUNCH_BP = [15 * CV.MPH_TO_MS, 35 * CV.MPH_TO_MS]
BLEND_LAUNCH_V = [1.5, 0.]  # m/s^2


class SetSpeedBlend(SetSpeedPull):
  """Blended, the Mazda's other way: the MPC (leads, at the bar's following time) and cruise (the stock curve under
  the set speed) drive, and the model's request takes over only as far as it plans a slowdown, with the pull's weight
  without its lead fade, so the model's own distance to a lead doesn't count:
    acc = min(mpc, cruise target)
    request = acc - (1 - w) * max(acc - model, 0)"""
  def update(self, output_a_target_e2e, a_cruise, v_ego, v_cruise, a_mpc, model, grade=0., catch_up=0., following=False):
    """following: a lead ahead beyond the bar's gap, the MPC's to follow: the model hanging back to its own ~3 s
    (-0.2 to -0.3, its plan ~1.3 m/s down) isn't a slowdown then, only firm braking or a big planned drop is"""
    if following:
      self._update_weight(output_a_target_e2e, v_ego, model, drop_bp=BLEND_FOLLOW_DROP_BP, brake_bp=BLEND_FOLLOW_BRAKE_BP)
    else:
      self._update_weight(output_a_target_e2e, v_ego, model)
    if v_ego < v_cruise:
      launch = min(output_a_target_e2e, float(np.interp(v_ego, BLEND_LAUNCH_BP, BLEND_LAUNCH_V)))
      target = min(a_cruise, max(stock_cruise_accel(v_ego, v_cruise, grade, catch_up), launch))
    else:
      target = a_cruise
    acc = min(a_mpc, target)
    return acc - (1. - self.w) * max(acc - output_a_target_e2e, 0.0)


# Model-led, the Mazda's other arbitration (MazdaLongMode 1): the model drives, the MPC a safety net. Drives 5-22,
# 3.9 engaged hours: alongside the driver the model's request was within 0.3 of their accel 59% of the time, the MPC's
# 45%; its launch (+1.43 over the first 3 s, the driver +1.41) and its stops (a glide to ~50 m, then building, the
# brake beginning where even braking needs 1.3 to 1.6, the driver's 1.1 to 1.45) were the driver's. 90 of the 234
# interventions were the MPC braking for a lead that wasn't braking (-0.33 sent, the model -0.01, the driver -0.08),
# 31 the set-speed pull overriding a hesitating model (+0.40 sent, the model +0.07, the driver -0.33), 14 the curve
# limit; those the model would have avoided. Where it's softer the planner stays: under 5 s to collision the MPC
# asked -1.56 to its -1.22, and it asked -1.2 where even braking to a light needed -1.85 (the plan brake covers it)
# Model pull: the set speed lifts the model's request toward the stock MRCC's pull, but no more than MODEL_PULL_OVER
# above what the model asks, fading out as the model slows (drives 24, 26: on an open road the model's request
# hovers about 0, crossing it 22-33 times a minute; a lift switched by its sign jerked the request 6.0 m/s^3 at the
# 99th percentile near the set speed, the fade 0.6; 40 % of open-road time sat 5+ mph under the set speed with the
# model at -0.00, the lift averaging +0.13, the fade's +0.20. Fading from -0.1 to -0.4 instead lifted the model's
# -0.3 glide to a red light and its slowing on a closing lead: exploit_sim's model stops crashed 15 for 12), within
# a lead's gap (the model follows it), and as the model's own plan slows (a glide to a light at -0.27, a closing lead
# the camera lost for a second but the model still sees: the plan reads them, the request alone doesn't; on the open
# road the plan gates cost 0.02 of the lift)
MODEL_PULL_OVER = 0.3  # m/s^2
MODEL_PULL_GAP_BEYOND = 1.0  # s of road beyond the IDM gap: the full pull; none inside the gap (drive 31: the pull, on
                             # down to 1.5 s, drove into the bar's gap at 75 mph, the net then held the MPC to a glide)
MODEL_PULL_TTC_BP, MODEL_PULL_TTC_W = [10., 20.], [0., 1.]  # s to a lead at the closing speed: no pull / full (exploit_sim: closing
                                                            # 3.3 m/s at 2.5 s with the lift on, the MPC then braked -0.72 for -0.30)
MODEL_PULL_VETO_BP, MODEL_PULL_VETO_W = [-0.2, 0.], [0., 1.]  # the model's request: slowing, no pull / full
MODEL_PULL_PLAN_BP, MODEL_PULL_PLAN_W = [-0.4, -0.15], [0., 1.]  # what the model's plan implies 6-10 s on: slowing, no pull / full
PLAN_STOP_V = 1.5  # m/s: a plan down to this is a stop, the model's own


def plan_stops(model) -> bool:
  """Whether the model means to stop: shouldStop, or its plan down to PLAN_STOP_V"""
  if getattr(getattr(model, 'action', None), 'shouldStop', False):
    return True
  low = plan_low_point(model)
  return low is not None and low[0] < PLAN_STOP_V


# The desired gap of the Intelligent Driver Model (Treiber, Hennecke & Helbing, Phys. Rev. E 2000): the stop distance,
# the bar's time at our speed, and the closing term v x dv / (2 sqrt(a b)), the gap an approach at this closing speed
# needs to end at the bar's with comfortable braking. It grows with the closing speed, so a car is driven up to from
# beyond it and the gap is never driven through: the driver's rule at highway speed (drive 31), the gap strictly over
# the bar's whether following or coming up on a car. As a time: the bar's headway plus dv / (2 sqrt(a b)), a variable
# time headway in the closing speed (Yanakiev & Kanellakopoulos, IEEE Trans. Veh. Technol. 1998). a and b are the
# IDM's comfortable acceleration and deceleration; a lead pulling away shrinks neither (the bar's is the least).
# Model-led the MPC follows a headway grown with the closing speed too, MPC_HEADWAY_GAIN, so it brakes for the gap it
# will need and arrives at the bar's from above (hwy_sim: at the bar's alone it took 8 s to get back over the bar from
# 2.0 s, 17 s from 1.6). The gain is a heuristic, under the IDM's 0.45: the MPC's safe distance already holds a
# closing term, (v^2 - v_lead^2) / (2 x 2.5) (long_mpc's comfort brake), near the IDM's, and the IDM's on top braked
# -1.9 for a car 13 mph slower seen 124 m ahead, -2.8 for one braking -2.9 (hwy_sim). It is a following policy, for a
# car driving ahead: a stopped or crawling car is the lead approach's and the MPC's own (queue_sim: the headway grown
# with our whole speed braked -2.8 to -3.5 for stopped cars seen at 70-95 m, where -1.6 to -2.0 did), so it fades in
# over MPC_HEADWAY_LEAD_V of the lead's speed and is bounded at MPC_HEADWAY_MAX (both heuristics)
IDM_A, IDM_B = 0.73, 1.67  # m/s^2
MPC_HEADWAY_GAIN = 0.2  # s per m/s of closing
MPC_HEADWAY_MAX = 1.0  # s
MPC_HEADWAY_LEAD_V = [2., 5.]  # m/s: a crawl, none / full


def idm_headway(t_follow: float, closing: float) -> float:
  """T + dv / (2 sqrt(a b)), s; closing: our speed over the lead's"""
  return t_follow + max(closing, 0.) / (2 * np.sqrt(IDM_A * IDM_B))


def mpc_headway(t_follow: float, closing: float, v_lead: float) -> float:
  """The MPC's following time, model-led: the bar's grown with the closing speed on a car driving ahead"""
  w = float(np.interp(v_lead, MPC_HEADWAY_LEAD_V, [0., 1.]))
  return t_follow + min(MPC_HEADWAY_GAIN * max(closing, 0.), MPC_HEADWAY_MAX) * w


def idm_gap(v_ego: float, closing: float, t_follow: float, stop: float = 4.) -> float:
  """s* = s0 + v T + v dv / (2 sqrt(a b)), m"""
  return stop + v_ego * idm_headway(t_follow, closing)


def model_pull(a_model: float, a_cruise: float, v_ego: float, v_cruise: float, lead=None, grade: float = 0.,
               catch_up: float = 0., model=None, t_follow: float = 2.2) -> float:
  """The model's request clipped to cruise (never over the set speed), lifted toward the stock pull as far as the model agrees.
  lead: the radar's, present or not; t_follow: the bar's time, for the IDM gap the pull is off inside"""
  base = min(a_model, a_cruise)
  w = float(np.interp(a_model, MODEL_PULL_VETO_BP, MODEL_PULL_VETO_W))
  if lead is not None and lead.present:
    closing = v_ego - lead.vLead
    gap = idm_gap(v_ego, closing, t_follow)
    w *= float(np.interp(lead.dRel, [gap, gap + MODEL_PULL_GAP_BEYOND * v_ego], [0., 1.]))
    if closing > 0.1:
      w *= float(np.interp(lead.dRel / closing, MODEL_PULL_TTC_BP, MODEL_PULL_TTC_W))
  if model is not None:
    if plan_stops(model):
      return base
    implied = plan_implied_accel(v_ego, model)
    if implied is not None:
      w *= float(np.interp(implied, MODEL_PULL_PLAN_BP, MODEL_PULL_PLAN_W))
  if w <= 0.:
    return base
  pull = min(a_cruise, stock_cruise_accel(v_ego, v_cruise, grade, catch_up), base + MODEL_PULL_OVER * w)
  return max(base, pull)


# Bend floor, model-led: the model slows for a bend more than the Mazda's driver (drive 26: a 20 m corner taken at
# 7-10 mph, 1.1-1.3 sideways, the driver's median 2.44 and 90th percentile 3.43 across drives 5-22), its request still
# -0.5 past the apex and not positive until 6 s after it. In a bend on an open road, the plan not a stop, the request
# is floored at what the curve limit's own envelope allows: the speed each bend on the path allows at CURVE_LAT_V
# sideways, v = sqrt(a_lat / curvature), the steady deceleration that reaches it before the bend (curve_accel), 0 at it,
# and out of it the acceleration that keeps every point ahead under its allowed speed, by the longitudinal share the
# sideways accel now leaves (curve_exit_accel), never over the stock pull or the set speed. The same envelope caps the
# request from above (CurveLimit), so the bend is driven at the envelope whatever the model asks: slowed before, held
# through, pulled out of. Basis: the lateral-acceleration speed envelope and friction ellipse of the g-g diagram
# (Milliken & Milliken, Race Car Vehicle Dynamics, 1995), drivers holding a speed-dependent lateral ceiling and
# accelerating out as it eases (Reymond, Kemeny, Droulez & Berthoz, Human Factors 2001; Bosetti, Da Lio & Saroldi,
# Eur. Transp. Res. Rev. 2014). That corner at 2.0 sideways allows 14 mph, not 7.
# In a bend: where the set speed would use the envelope's sideways accel, curvature * v_cruise^2 against CURVE_LAT_V at
# the set speed, faded in from half of it (Rugh & Shamma 2000). Speed-independent, so a corner crawled at 7 mph is
# still a bend; a straight's curvature at speed reads 0.001-0.002 (drives 24, 26: p90), 1.2 at 54 mph set, under the
# half. Not on a straight: the envelope there is the stock pull, and the model's braking for a light would be lifted
# to it. And only while the model's own plan agrees, the pull's band on what it implies 6-10 s on (MODEL_PULL_PLAN_BP):
# the corner's request was -0.4 to -0.9 with its plan 15-20 mph 6 s on; a plan slowing is braking for something real
# Into the bend the floor above waits for the bend, and the model brakes for it harder than the envelope needs: drive
# 28's 24 m corner, its plan wanted 13.7 mph at the apex (its request -0.85 to -1.09 from 62 m before it) where the
# envelope allowed 18-20, the car got 17. While the plan's braking is explained by the bend alone (its lowest speed in
# the bend, not before it, and at least BEND_ENTRY_PLAN_FRAC of what the envelope allows there; no lead, no stop) the
# request is held up to the curve limit's own cap, and so is the plan brake's: the envelope bounds the request from both
# sides, the speed profile along a fixed path under a lateral bound (Velenis & Tsiotras 2008; Lipp & Boyd 2014), on the
# cap's glide-then-brake profile when one is on. The 0.6 and the 20 m are heuristics: that corner's plan was 76% of the
# envelope's lowest speed; a queue crawling in a bend would be 35%
BEND_FLOOR_SET_W = [0.5, 1.0]  # of the envelope's sideways accel at the set speed
BEND_FLOOR_GAP = 2.5  # s: a lead nearer than this is the MPC's and the model's to follow
BEND_ENTRY_BEFORE = 20.  # m: the plan's lowest speed this far before the bend's first slow point is still the bend's
BEND_ENTRY_PLAN_FRAC = 0.6  # of the envelope's lowest allowed speed: a plan slowing further is for something else


def bend_floor(a_model: float, a_cruise: float, v_ego: float, v_cruise: float, model, lead_d: float | None,
               grade: float = 0., catch_up: float = 0.) -> float:
  """The model's request, no lower than the curve envelope allows through a bend on an open road"""
  if lead_d is not None and lead_d < BEND_FLOOR_GAP * v_ego:
    return a_model
  env = curve_envelope(v_ego, model)
  implied = plan_implied_accel(v_ego, model)
  if env is None or implied is None or plan_stops(model):
    return a_model
  lat_set = env.curvature_now * v_cruise ** 2 / float(np.interp(v_cruise, CURVE_LAT_BP, CURVE_LAT_V))
  w = float(np.interp(lat_set, BEND_FLOOR_SET_W, [0., 1.])) * float(np.interp(implied, MODEL_PULL_PLAN_BP, MODEL_PULL_PLAN_W))
  if w <= 0.:
    return a_model
  out = curve_exit_accel(v_ego, model)
  floor = min(out, a_cruise, stock_cruise_accel(v_ego, v_cruise, grade, catch_up)) if out > 0. else out
  return max(a_model, a_model + w * (floor - a_model))


def bend_entry_floor(v_ego: float, model, curve_cap: float | None, lead_d: float | None) -> float | None:
  """Into a bend, the curve limit's cap as a floor on the model's request too, while the plan's braking is explained by
  the bend alone: no lead within BEND_FLOOR_GAP, no stop, the plan's lowest speed in the bend (not before it) and at
  least BEND_ENTRY_PLAN_FRAC of what the envelope allows there. None otherwise"""
  if curve_cap is None or (lead_d is not None and lead_d < BEND_FLOOR_GAP * v_ego) or plan_stops(model):
    return None
  env = curve_envelope(v_ego, model)
  low = plan_low_point(model)
  if env is None or low is None:
    return None
  slow = env.v_ok < v_ego - CURVE_MARGIN
  if not slow.any():
    return None
  v_low, d_low = low
  if d_low < float(env.dists[slow].min()) - BEND_ENTRY_BEFORE or v_low < BEND_ENTRY_PLAN_FRAC * float(env.v_ok.min()):
    return None
  return curve_cap


# Cut-in softening, the Mazda's. A car that cuts in (or that a lane change puts ahead) inside the bar's distance makes
# the MPC brake at once, also when it's pulling away; the stock MRCC lets go of the gas or brakes gently. For a new
# lead with time to spare, the MPC's braking starts at CUTIN_FLOOR and may grow by CUTIN_FLOOR_RATE per s; nearer
# or closing fast (CUTIN_SAFE_TTC, CUTIN_SAFE_GAP) the softening fades out and it brakes as the MPC asks
CUTIN_JUMP = 4.  # m the lead's distance drops in a frame: another car, ...
CUTIN_JUMP_FRAC = 0.15  # ... and by this much of it, well over the camera's few % of noise (a false cut-in softened a
                        # lead braking hard in follow_sim)
LEAD_GONE = 1.  # s a lead may drop out (the camera's flicker) and come back as the same one
CUTIN_FLOOR = -0.15  # m/s^2
# exploit_sim: a cut-in 0.8-1.5 s ahead that then brakes at -2 to -4 crashed more than upstream with [5, 8] and 0.5,
# the braking lost while softened not made up; [8, 12] and 1.0 crash as often as no softening and keep most of it
# (a cut-in that doesn't brake peaks at -1.35, -1.23 before, -1.66 unsoftened). No drive (2-14) had one under 8 s
CUTIN_FLOOR_RATE = 1.0  # m/s^3
CUTIN_FLOOR_END = -3.5  # the softening is over
CUTIN_SAFE_TTC = [8., 12.]  # s to collision: none / full softening
CUTIN_SAFE_GAP = [0.8, 1.2]  # s behind the lead: none / full softening (0.5-0.8 let a freeway cut-in close to 0.7 s)


class NewLead:
  """Whether the lead is another car than the last one: none for longer than LEAD_GONE before, or CUTIN_JUMP nearer
  (and frac of the distance)"""
  def __init__(self, dt=DT_MDL, frac=CUTIN_JUMP_FRAC):
    self.dt = dt
    self.frac = frac
    self.reset()

  def reset(self):
    self.last_d = None
    self.gone = 0.

  def update(self, d):
    if d is None:
      self.gone += self.dt
      if self.gone > LEAD_GONE:
        self.last_d = None
      return False
    new = self.last_d is None or self.last_d - d > max(CUTIN_JUMP, self.frac * self.last_d)
    self.last_d, self.gone = d, 0.
    return new


CUTIN_AWAY = 0.3  # m/s the new lead is faster: pulling away, the floor holds ...
CUTIN_AWAY_HOLD = 8.  # ... for up to this long


class CutInSoftening:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.floor = None  # the MPC's braking allowed, while softening
    self.held = 0.
    self.new_lead = NewLead(dt)

  def reset(self):
    self.floor = None
    self.new_lead.reset()

  def update(self, a_mpc, mpc_lead, v_ego, lead):
    """The MPC's request, its braking softened for a new lead"""
    d = lead.dRel if lead.present else None
    if self.new_lead.update(d):
      self.floor, self.held = CUTIN_FLOOR, 0.
    elif self.floor is not None:
      if d is not None and lead.vLead - v_ego > CUTIN_AWAY and self.held < CUTIN_AWAY_HOLD:
        self.held += self.dt  # pulling away: the gap opens by itself
      else:
        self.floor -= CUTIN_FLOOR_RATE * self.dt
      if self.floor < CUTIN_FLOOR_END:
        self.floor = None
    if self.floor is None or d is None or not mpc_lead or a_mpc >= self.floor or lead_braking(lead, v_ego):
      return a_mpc
    closing = v_ego - lead.vLead
    ttc = d / closing if closing > 0.1 else float('inf')
    safe = min(float(np.interp(ttc, CUTIN_SAFE_TTC, [0., 1.])), float(np.interp(d / max(v_ego, 1.), CUTIN_SAFE_GAP, [0., 1.])))
    return a_mpc + safe * (self.floor - a_mpc)


# Lead braking, the Mazda's: the model's estimate of the lead's accel (aLeadK) under this, or closing in on it
# needing real braking (a stopped car, a jam's end), and the noise-calming
# layers below (the lead speed filter, the gap dead band, lead smoothing, the output smoother) let go at once, so
# none of them delays braking for a lead that really brakes (follow_sim: a lead braking at -4 from the bar's gap).
# exploit_sim: a lead braking at -0.6 to -0.95 for seconds, under -1.0 passed for steady, and the layers started braking
# 3.25 s after it (upstream 1.2 s, the worst nearest at 1.3 s to collision, upstream 2.5 s); from -0.6, 1.55 s
LEAD_BRAKING = -0.6  # m/s^2
LEAD_BRAKING_GAP = 8.  # s: a lead farther than this doesn't count


LEAD_BRAKING_NEED = 0.7  # m/s^2: or closing in on it needs this much braking to stop before the stop distance
LEAD_BRAKING_STOP = 4.  # m


def lead_braking(lead, v_ego) -> bool:
  if not (lead.present and lead.dRel < LEAD_BRAKING_GAP * max(v_ego, 1.)):
    return False
  closing = v_ego - lead.vLead
  need = closing ** 2 / (2 * max(lead.dRel - LEAD_BRAKING_STOP, 0.5)) if closing > 0. else 0.
  return bool(lead.aLeadK < LEAD_BRAKING or need > LEAD_BRAKING_NEED)


def lead_pulling_away(lead, v_ego) -> bool:
  """A lead speeding up away from us at low speed. lead: a LeadView, its speed (vLead) and accel (aLeadK) filtered,
  with the raw ones under it"""
  return bool(lead.present and v_ego < LEAD_AWAY_SPEED and lead.aLeadK > LEAD_AWAY_ACCEL and
              lead._lead.vLead > lead.vLead) if isinstance(lead, LeadView) else False


# Safety net, model-led: how much of the MPC's braking for a lead passes. All of it while the lead brakes
# (lead_braking), within NET_TTC to collision, inside the IDM's desired gap (idm_gap: the bar's gap at our speed plus
# the closing term) or NET_NEAR, a stopped or crawling car within NET_STOPPED_D, or a new lead's first NET_NEW_LEAD
# (the model reads a cut-in about a second late); the MPC's cruise and e2e solutions pass as they are. Beyond the IDM
# gap its braking is limited to the kinematic match to that gap, the lead's own deceleration + margin x closing^2 /
# (2 x room), room at least NET_MIN_ROOM, and no more than a glide at NET_GLIDE while closing under NET_SLOW_CLOSING
# (a jam's end slowing at -0.35 is followed at -0.35; a glide alone let the gap erode until the gate opened and the
# MPC's -1.7 came through all at once). The margin is NET_MARGIN beyond NET_TTC_FAR to collision and grows to
# NET_MARGIN_NEAR at NET_TTC, so at town speed the MPC comes through by degrees as a jam's end nears; at highway speed
# the IDM gap opens first. Drives 5-22: 118 highway over-brakes (20 s+ to collision, median -0.63 for 4 s, 4.9 mph
# lost, 1.1 mph under the lead at the end) needed -0.39; no cut-in in 4.1 h had under 8 s to collision, the two late
# brakes had 10-11. The gate was a 1.2 s gap: drive 31, at 65-75 mph, leads seen at 2.1-2.8 s closing 2-3 m/s were
# glided at -0.3 for 4-8 s while the gap went under the bar's 2.2 s (2.0 s three times, 1.65 s once), the driver
# braking or pressing RES. The floor eases up at NET_RATE_UP when the full regime ends, and drops at once when the
# need grows
NET_TTC, NET_TTC_FAR = 10., 20.  # s
NET_NEAR = 10.  # m
NET_STOPPED_V, NET_STOPPED_D = 2., 60.  # m/s, m
NET_NEW_LEAD = 1.0  # s
NET_NEW_LEAD_FRAC = 0.3  # of the distance, the jump that is another car (a cut-in at the bar halves it; the camera's noise
                         # at twice the fitted level made a 15 % jump once a minute and gave the MPC a full second)
NET_MARGIN, NET_MARGIN_NEAR = 1.3, 4.
NET_MIN_ROOM = 5.  # m
NET_STOP_DISTANCE = 4.  # m
NET_CLOSING_TAU = 1.0  # s
NET_LEAD_ACCEL_TAU = 2.0  # s: the camera's lead acceleration swings +-0.3 from second to second; a jam's end holds -0.35
NET_SLOW_CLOSING = 0.5  # m/s
NET_GLIDE = -0.3  # m/s^2
NET_RATE_UP = 1.0  # m/s^3


class SafetyNet:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.closing = FirstOrderFilter(0., NET_CLOSING_TAU, dt)
    self.a_lead = FirstOrderFilter(0., NET_LEAD_ACCEL_TAU, dt)
    self.new_lead = NewLead(dt, NET_NEW_LEAD_FRAC)
    self.reset()

  def reset(self):
    self.closing.x = 0.
    self.a_lead.x = 0.
    self.new_lead.reset()
    self.new_time = float('inf')
    self.floor = None  # the least braking allowed while limiting, None in the full regime or without a lead
    self.limited = False  # the floor held the MPC back last cycle

  def update(self, a_mpc, mpc_lead, v_ego, lead, t_follow):
    """The MPC's request, its braking for a lead limited outside the safety regime"""
    d = lead.dRel if lead.present else None
    if self.new_lead.update(d):
      self.closing.x = v_ego - lead.vLead
      self.a_lead.x = 0.
      self.new_time = 0.
    elif d is not None:
      self.closing.update(v_ego - lead.vLead)
      self.a_lead.update(lead.aLeadK)
      self.new_time += self.dt
    if d is None or not mpc_lead:
      self.floor, self.limited = None, False
      return a_mpc
    c = max(self.closing.x, 0.)  # filtered: the camera's lead speed jumps (a lead really braking is lead_braking's)
    ttc = d / c if c > 0.1 else float('inf')
    gap = idm_gap(v_ego, self.closing.x, t_follow, NET_STOP_DISTANCE)
    if (lead_braking(lead, v_ego) or ttc < NET_TTC or d < max(gap, NET_NEAR) or
        (lead.vLead < NET_STOPPED_V and d < NET_STOPPED_D) or self.new_time < NET_NEW_LEAD):
      self.floor, self.limited = a_mpc, False  # the limit, when it comes, eases up from here
      return a_mpc
    room = max(d - gap, NET_MIN_ROOM)
    margin = float(np.interp(ttc, [NET_TTC, NET_TTC_FAR], [NET_MARGIN_NEAR, NET_MARGIN]))
    need = c ** 2 / (2 * room) if c > NET_SLOW_CLOSING else 0.
    target = min(NET_GLIDE, min(self.a_lead.x, 0.) - margin * need)
    self.floor = target if self.floor is None else min(target, self.floor + NET_RATE_UP * self.dt)
    self.limited = a_mpc < self.floor
    return max(a_mpc, self.floor)


# Lead speed filter, the Mazda's. The camera's estimate of a lead's speed jumps about +-1.5 m/s from second to second,
# and at the bar's gap the MPC answers each jump (follow_sim: 55-75 request reversals a minute). The MPC gets the lead's
# speed low-passed over LEAD_SPEED_TAU; a reading LEAD_SPEED_DROP under it for LEAD_SPEED_DROP_TIME, the lead really
# braking, is followed within LEAD_SPEED_FAST_TAU. A new lead starts from its own reading
LEAD_SPEED_TAU = 1.0  # s
LEAD_SPEED_FAST_TAU = 0.2  # s
LEAD_SPEED_DROP = 2.0  # m/s
LEAD_SPEED_DROP_TIME = 0.3  # s
# a lead pulling away, as at a green light: its accel (filtered) over LEAD_AWAY_ACCEL and its reading over the
# filtered speed, under LEAD_AWAY_SPEED, is followed within LEAD_SPEED_FAST_TAU too, and the lead smoothing lets the
# MPC's rising request through. Route 34 at a green: the lead went 2 -> 16 mph and 7 -> 35 m ahead while the MPC,
# its lead 1 s behind and its rise smoothed over 1.5 s, asked -0.05 to +0.99
LEAD_AWAY_ACCEL = 0.5  # m/s^2
LEAD_AWAY_SPEED = 18 * CV.MPH_TO_MS  # leadaway_sim: as much keeping up as any higher limit at a green and in stop and go,
# and no more request reversals behind a jerky driver in town (25 mph: 22 -> 29 a minute, 35: 33), no closer to a
# lead or a stopped car in any case
# the model's lead accel (aLeadK) is noisy too, one frame under LEAD_BRAKING passing for a braking lead: smoothed over
# LEAD_ACCEL_TAU, and from LEAD_ACCEL_HARD at once
LEAD_ACCEL_TAU = 0.2  # s
LEAD_ACCEL_HARD = -2.5  # m/s^2
# how noisy the camera's lead speed is now: the rms of its frame-to-frame jumps over LEAD_NOISE_TAU. Noise jumps a lot
# from frame to frame, a lead really slowing barely (-1 m/s^2: 0.05 m/s a frame)
LEAD_NOISE_TAU = 5.  # s


class LeadView:
  """a lead with its speed and accel filtered, for the MPC and the layers"""
  def __init__(self, lead, v_lead, v_ego, a_lead, v_noise=None):
    self._lead = lead
    self.vLead = v_lead
    self.vRel = v_lead - v_ego
    self.aLeadK = a_lead
    self.vNoise = v_noise  # m/s rms of the raw speed's frame-to-frame jumps

  def __getattr__(self, name):
    return getattr(self._lead, name)


class RadarView:
  """a radarState with its first lead replaced, for the MPC"""
  def __init__(self, radar, lead_one):
    self.leadOne = lead_one
    self.leadTwo = radar.leadTwo


class LeadSpeedFilter:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.v = None
    self.a = 0.
    self.drop_time = 0.
    self.raw_prev = None
    self.jump_var = None
    self.new_lead = NewLead(dt)

  def reset(self):
    self.v = None
    self.a = 0.
    self.drop_time = 0.
    self.raw_prev = None
    self.jump_var = None
    self.new_lead.reset()

  def update(self, lead, v_ego):
    """the lead for the MPC, its speed filtered"""
    d = lead.dRel if lead.present else None
    if self.new_lead.update(d) or self.v is None:
      self.v, self.a, self.drop_time, self.raw_prev = lead.vLead, lead.aLeadK, 0., None
    if d is None:
      self.raw_prev = None
      return lead
    if self.raw_prev is not None:
      jump2 = (lead.vLead - self.raw_prev) ** 2
      self.jump_var = jump2 if self.jump_var is None else self.jump_var + (jump2 - self.jump_var) * self.dt / (LEAD_NOISE_TAU + self.dt)
    self.raw_prev = lead.vLead
    noise = float(np.sqrt(self.jump_var)) if self.jump_var is not None else None
    a_raw = lead.aLeadK
    self.a = a_raw if a_raw <= LEAD_ACCEL_HARD else self.a + (a_raw - self.a) * self.dt / (LEAD_ACCEL_TAU + self.dt)
    view = LeadView(lead, self.v, v_ego, self.a, noise)
    self.drop_time = self.drop_time + self.dt if lead.vLead < self.v - LEAD_SPEED_DROP else 0.
    fast = self.drop_time >= LEAD_SPEED_DROP_TIME or lead_braking(view, v_ego) or lead_pulling_away(view, v_ego)
    tau = LEAD_SPEED_FAST_TAU if fast else LEAD_SPEED_TAU
    self.v += (lead.vLead - self.v) * self.dt / (tau + self.dt)
    return LeadView(lead, self.v, v_ego, self.a, noise)


# Gap dead band, the Mazda's. At the bar's gap, the speeds matched, the MPC still answers every bit of the camera's
# noise (follow_sim: 50-80 request reversals a minute at the bar, perfectly steady without the noise). Like a
# production ACC's dead band: in a band around the bar's gap with the speeds about matched, its request fades to a
# hold (0); out of the band, or asking to brake firmly, it comes back fast
# s behind the lead beyond the bar's time (+ farther): the gap floats behind the bar, not nearer; the driver wants the
# request steady more than the gap exact. The MPC aims DEADBAND_MPC_BIAS farther than the bar, as with the camera's
# noise it settles ~0.2 s nearer than it aims: at the bar's time + its stop distance then, inside the band
DEADBAND_GAP_IN, DEADBAND_GAP_OUT = (0.0, 0.6), (-0.1, 0.8)
DEADBAND_MPC_BIAS = 0.2  # s
# holding, it matches the lead's speed gently from a slow filter of the difference, so it doesn't drift nearer; the
# speed difference for the band is that slow one too, the camera's noise not flipping it in and out
DEADBAND_HOLD_GAIN, DEADBAND_HOLD_MAX, DEADBAND_HOLD_TAU = 0.12, 0.2, 3.0  # 1/s, m/s^2, s
DEADBAND_DV_IN, DEADBAND_DV_OUT = 0.8, 1.5  # m/s between the lead's speed and ours, slowly filtered
DEADBAND_FIRM = -0.5  # m/s^2: the MPC asking for this or harder leaves the band
DEADBAND_NEAR = 1.0  # s over the bar's gap: a lead farther than this isn't followed yet
DEADBAND_IN_TIME, DEADBAND_OUT_TIME = 1.0, 1.0  # s to fade in and out (firm braking: at once)
# the camera's noise varies: the gap for the band is smoothed over DEADBAND_GAP_TAU, and the speed thresholds widen with
# the lead speed's noise the lead speed filter measures (vNoise, frame-to-frame jumps), up to 2x
DEADBAND_GAP_TAU = 1.0  # s
DEADBAND_NOISE_REF = 0.45  # m/s rms jumps the thresholds are set for (follow_sim's noise fitted to the drives)
DEADBAND_NOISE_SCALE_MAX = 2.0


class GapDeadband:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.w = 0.  # 1: holding
    self.inside = False
    self.dv = 0.  # m/s, the lead's speed less ours, slowly filtered
    self.err = None  # s, the gap beyond the bar's time, smoothed

  def reset(self):
    self.w = 0.
    self.inside = False
    self.dv = 0.
    self.err = None

  def update(self, a_mpc, mpc_lead, v_ego, lead, t_follow):
    """The MPC's request, held in the band around the bar's gap: matching the lead's speed gently"""
    if not (mpc_lead and lead.present and v_ego > 1.):
      self.inside = False
    else:
      err = lead.dRel / v_ego - t_follow  # s behind the lead beyond the bar's time
      self.err = err if self.err is None else self.err + (err - self.err) * self.dt / (DEADBAND_GAP_TAU + self.dt)
      dv = lead.vLead - v_ego
      self.dv += (dv - self.dv) * self.dt / (DEADBAND_HOLD_TAU + self.dt)
      noise = getattr(lead, 'vNoise', None)
      scale = float(np.clip(noise / DEADBAND_NOISE_REF, 1., DEADBAND_NOISE_SCALE_MAX)) if noise is not None else 1.
      if lead.dRel > (t_follow + DEADBAND_NEAR) * v_ego or a_mpc <= DEADBAND_FIRM or lead_braking(lead, v_ego):
        self.inside = False
      elif self.inside:
        self.inside = DEADBAND_GAP_OUT[0] < self.err < DEADBAND_GAP_OUT[1] and abs(self.dv) < DEADBAND_DV_OUT * scale
      else:
        self.inside = DEADBAND_GAP_IN[0] < self.err < DEADBAND_GAP_IN[1] and abs(self.dv) < DEADBAND_DV_IN * scale
    if self.inside:
      self.w = min(self.w + self.dt / DEADBAND_IN_TIME, 1.)
    elif a_mpc <= DEADBAND_FIRM or (lead.present and lead_braking(lead, v_ego)):
      self.w = 0.  # firm braking: at once
    else:
      self.w = max(self.w - self.dt / DEADBAND_OUT_TIME, 0.)
    hold = float(np.clip(DEADBAND_HOLD_GAIN * self.dv, -DEADBAND_HOLD_MAX, DEADBAND_HOLD_MAX))
    return (1. - self.w) * a_mpc + self.w * hold


# Stopped lead memory, the Mazda's. A lead stopped close ahead that drops out of the camera for a frame looks like an
# open road, and the planner would pull away toward it (follow_sim: +0.9 m/s^2 4 m behind a stopped car). For
# STOPPED_LEAD_HOLD after such a lead was last seen there's no gas; it's over as soon as the lead is seen again.
# So for BRAKING_LEAD_HOLD after a lead last seen braking (lead_braking): exploit_sim, a braking lead lost for 0.5-2 s,
# the pull and the MPC without it asked +0.3 to +0.5 for ~1.5 s, hitting at 8 m/s where upstream didn't
STOPPED_LEAD_V, STOPPED_LEAD_D, STOPPED_LEAD_EGO = 1.0, 15., 5.  # m/s lead, m ahead, m/s ours
STOPPED_LEAD_HOLD = 1.0  # s
BRAKING_LEAD_HOLD = 1.5  # s


class StoppedLeadMemory:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.left = 0.

  def reset(self):
    self.left = 0.

  def update(self, lead, v_ego):
    """The cap on the request (no gas), None for none"""
    if lead.present:
      stopped_close = lead.vLead < STOPPED_LEAD_V and lead.dRel < STOPPED_LEAD_D and v_ego < STOPPED_LEAD_EGO
      self.left = STOPPED_LEAD_HOLD if stopped_close else 0.
      if lead_braking(lead, v_ego):
        self.left = max(self.left, BRAKING_LEAD_HOLD)
      return None
    self.left = max(self.left - self.dt, 0.)
    return 0. if self.left > 0. else None


# Lead smoothing, the Mazda's. The camera's estimate of a lead's speed jumps +-1.5 m/s from second to second, and the
# MPC following it asks for -0.05 to +0.35 and back every few seconds, felt in blend where it drives. With room
# behind the lead its request is smoothed, the faster the firmer it brakes; near the bar's gap, or from
# LEAD_SMOOTH_FIRM, it goes through
LEAD_SMOOTH_TAU = 1.5  # s
LEAD_SMOOTH_DOWN_BP, LEAD_SMOOTH_DOWN_TAU = [-0.5, -0.2], [0.3, 1.5]  # m/s^2 asked for: s on the way down
LEAD_SMOOTH_MARGIN = 0.3  # s over the bar's following time, and nearer: no smoothing
LEAD_SMOOTH_FIRM = -0.5  # m/s^2, and harder: no smoothing


class LeadSmoothing:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.a = None

  def reset(self):
    self.a = None

  def update(self, a_mpc, mpc_lead, v_ego, lead, t_follow):
    room = lead.present and lead.dRel > (t_follow + LEAD_SMOOTH_MARGIN) * max(v_ego, 1.) and not lead_braking(lead, v_ego)
    away = a_mpc > (self.a if self.a is not None else a_mpc) and lead_pulling_away(lead, v_ego)
    if not mpc_lead or not room or a_mpc <= LEAD_SMOOTH_FIRM or self.a is None or away:
      self.a = a_mpc
    else:
      tau = LEAD_SMOOTH_TAU if a_mpc > self.a else float(np.interp(a_mpc, LEAD_SMOOTH_DOWN_BP, LEAD_SMOOTH_DOWN_TAU))
      self.a += (a_mpc - self.a) * self.dt / (tau + self.dt)
    return self.a


# Closing glide, the Mazda's. At highway speed, a lead the car is closing in on, e.g. a slowing jam ahead, caps the
# request at the gentle slowdown that would match its speed by the time the gap is down to the bar's,
# CLOSING_MARGIN x closing^2 / (2 x room): far off that's no gas, a glide, nearer a light brake, instead of the MPC's
# late and firmer one. The closing speed is filtered, with hysteresis and a hold, as the camera's lead speed is noisy
CLOSING_SPEED_BP, CLOSING_SPEED_W = [35 * CV.MPH_TO_MS, 45 * CV.MPH_TO_MS], [0., 1.]
CLOSING_ON, CLOSING_OFF = 1.5, 0.3  # m/s closing
# and only once the room to the bar's gap runs out soon at that closing: a lead 4 s ahead at about our speed, the
# camera's estimate of its speed jumping +-2 m/s, shouldn't hold the gas off against the set-speed pull
CLOSING_TIME_ON, CLOSING_TIME_OFF = 12., 20.  # s to use up the room
CLOSING_TAU = 2.  # s, the closing speed's filter
CLOSING_BEYOND_BAR = 1.0  # s: it starts only this far beyond the bar's gap; nearer, following is the MPC's
CLOSING_HOLD = 2.  # s it stays on at least
CLOSING_MARGIN = 1.5
CLOSING_MIN_ROOM = 5.  # m
CLOSING_FLOOR = -1.0  # m/s^2, harder is the MPC's and the model's
CLOSING_STOP_DISTANCE = 4.  # m
CLOSING_RATE_DOWN, CLOSING_RATE_UP = 0.6, 0.3  # m/s^3
CLOSING_RELEASE = 0.5  # m/s^2: released, the cap is gone once it's back up to this


class ClosingGlide:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.closing = FirstOrderFilter(0., CLOSING_TAU, dt)
    self.on_time = 0.
    self.on = False
    self.cap = None  # m/s^2, None while it isn't capping
    self.new_lead = NewLead(dt)

  def reset(self):
    self.closing.x = 0.
    self.on = False
    self.on_time = 0.
    self.cap = None
    self.new_lead.reset()

  def update(self, v_ego, lead, t_follow, a_now):
    """The cap on the request, None for none. a_now: the request it starts from"""
    d = lead.dRel if lead.present else None
    if self.new_lead.update(d):
      self.closing.x = v_ego - lead.vLead  # a new lead starts from its own speed
    elif d is not None:
      self.closing.update(v_ego - lead.vLead)

    w = float(np.interp(v_ego, CLOSING_SPEED_BP, CLOSING_SPEED_W))
    room = max(d - (t_follow * lead.vLead + CLOSING_STOP_DISTANCE), CLOSING_MIN_ROOM) if d is not None else 0.
    closing = max(self.closing.x, 0.)
    time_left = room / closing if closing > 0.1 else float('inf')
    if d is None or w == 0.:
      self.on = False
    elif not self.on and self.closing.x > CLOSING_ON and time_left < CLOSING_TIME_ON and d > (t_follow + CLOSING_BEYOND_BAR) * v_ego:
      self.on, self.on_time = True, 0.
    elif self.on:
      self.on_time += self.dt
      if (self.closing.x < CLOSING_OFF or time_left > CLOSING_TIME_OFF) and self.on_time >= CLOSING_HOLD:
        self.on = False

    if self.on:
      target = min(w * max(-CLOSING_MARGIN * closing ** 2 / (2 * room), CLOSING_FLOOR), 0.)
      start = min(a_now, CLOSING_RELEASE) if self.cap is None else self.cap
      self.cap = float(np.clip(target, start - CLOSING_RATE_DOWN * self.dt, start + CLOSING_RATE_UP * self.dt))
    elif self.cap is not None:
      self.cap += CLOSING_RATE_UP * self.dt
      if self.cap >= CLOSING_RELEASE:
        self.cap = None
    return self.cap


# Output smoothing, the Mazda's. The planner's pick switches between the MPC, cruise, the model and the caps above,
# and a switch can step the request by 0.2-0.5 m/s^2, felt as a jerk. The request changes no faster than the stock
# MRCC's own (its p99 over 0.5 s, 5 drives): speeding up, or letting off the brake, and slowing gently; firmer braking
# goes through faster, and from SMOOTH_FIRM or for an FCW at once
SMOOTH_SPEED_BP = [0., 10 * CV.MPH_TO_MS, 40 * CV.MPH_TO_MS]
SMOOTH_RISE_V = [2.0, 0.8, 0.6]  # m/s^3
SMOOTH_FALL_V = [1.2, 1.1, 0.8]
SMOOTH_BRAKE_RELEASE = 1.0  # m/s^3, letting off the brake at least this fast
SMOOTH_FIRM_BP, SMOOTH_FIRM_JERK = [-1.0, -0.5], [5.0, 0.]  # m/s^2 asked for: extra m/s^3 allowed slowing down
SMOOTH_FIRM = -1.0  # m/s^2


class OutputSmoother:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.a = 0.

  def reset(self, a):
    self.a = a

  def update(self, a_target, v_ego, emergency=False):
    if emergency or a_target <= SMOOTH_FIRM:
      self.a = a_target
      return self.a
    rise = float(np.interp(v_ego, SMOOTH_SPEED_BP, SMOOTH_RISE_V))
    if self.a < 0.:
      rise = max(rise, SMOOTH_BRAKE_RELEASE)
    fall = float(np.interp(v_ego, SMOOTH_SPEED_BP, SMOOTH_FALL_V)) + float(np.interp(a_target, SMOOTH_FIRM_BP, SMOOTH_FIRM_JERK))
    self.a = float(np.clip(a_target, self.a - fall * self.dt, self.a + rise * self.dt))
    return self.a


# Set speed lowered, the Mazda's. Over the set speed cruise glides like the stock MRCC on a descent, barely slowing;
# but over it because the driver just lowered it (SET-) they want to slow down: for a while, or until within a mph
# of it, cruise slows as upstream does (to -0.5), with no glide. Coasting instead (-0.25) barely slowed the car down
# a steep descent, e.g. lowering for an S bend at its foot
SET_LOWERED_TIME = 30.  # s, at most: coasting from 10 mph over takes ~20 s
SET_LOWERED_DONE = 1. * CV.MPH_TO_MS
SET_LOWERED_STEP = 0.5 / 3.6  # m/s, a lower set speed than this counts


class SetSpeedLowered:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.prev = None
    self.left = 0.

  def update(self, v_cruise, v_ego):
    """Whether the driver lowered the set speed and the car is still slowing to it"""
    if self.prev is not None and v_cruise < self.prev - SET_LOWERED_STEP:
      self.left = SET_LOWERED_TIME
    self.prev = v_cruise
    if v_ego < v_cruise + SET_LOWERED_DONE:
      self.left = 0.
    self.left = max(self.left - self.dt, 0.)
    return self.left > 0.


# Curve limit, the Mazda's. Upstream slows for a curve only once the model's path within 6 s reaches 2.8 m/s^2
# sideways at the model's own planned speeds, by -0.5. Along the model's path within CURVE_HORIZON, the speed each
# bend allows at CURVE_LAT_ACCEL sideways, and the steady slowdown that gets there by then, cap the request: a ramp's
# bend ahead is slowed for well before it, not in it. Only once the model's path follows the ramp (in its lane).
# The sideways accel allowed is the driver's: at the apex of 15-24 m corners entered from 25+ mph, 2.80 median, 2.55 to
# 3.30 the quartiles (17 corners, drives 2-26); in 200-300 m highway curves at 50-60 mph 1.7-2.4 themselves and up to
# 2.7 accepted from openpilot. Less at speed, as drivers tolerate (Reymond, Kemeny, Droulez & Berthoz, Human Factors
# 2001; Bosetti, Da Lio & Saroldi, Eur. Transp. Res. Rev. 2014). Those figures are at the car (orientationRate.z[0] / v);
# the envelope reads the path ahead, whose curvature near drive 28's 24 m apex ran 1.2x that (the recorded cap within
# 10 m of the apex inverts to 0.043-0.044 1/m against 0.036 under the car), so the driver's 2.8 at the car is about 3.4
# on the path: 3.3 at low speed. One corner's evidence; the car's apex sideways is logged to check it
# Standard, the cap is the even braking to the tightest point: the gentlest profile that makes the apex speed, and the
# earliest, from the whole horizon (drive 28's 24 m corner: from 158 m before the apex, the driver from 106). With a plan
# brake profile tapped on the screen (gentle, early, late) the bend is approached as that profile approaches a stop:
# gliding at PLAN_BRAKE_GLIDE_ACCEL (or the even braking when that is gentler still) until the even braking reaches the
# profile's start, then braking at its share of it, down to CURVE_PROFILE_FLOOR. The driver's own corners (20 of 15-28 m
# entered from 25-37 mph, drives 4-28): off the gas 106 m before the apex (86-130 the quartiles), peak -2.44 (-2.75 to
# -2.26). A heuristic fitted to the driver, as the plan brake's profiles are, not a control law
CURVE_HORIZON = 8.  # s
CURVE_LAT_BP, CURVE_LAT_V = [10., 30.], [3.3, 2.6]  # m/s: m/s^2 sideways allowed, on the model's path
CURVE_MIN_DIST = 10.  # m
CURVE_MARGIN = 0.5  # m/s under the speed now before a bend counts
CURVE_FLOOR = -1.5  # m/s^2, the even braking's
CURVE_PROFILE_FLOOR = -2.0  # m/s^2, a profile's: under the driver's peaks
CURVE_RATE_DOWN, CURVE_RATE_UP = 0.8, 0.5  # m/s^3
CURVE_RELEASE = 0.5  # m/s^2: released, the cap is gone once it's back up to this


class CurveEnvelope(NamedTuple):
  lat_max: float  # m/s^2 sideways allowed at the speed now
  v_ok: np.ndarray  # m/s each point on the path within CURVE_HORIZON allows
  dists: np.ndarray  # m to each
  curvature: np.ndarray  # 1/m at each
  curvature_now: float  # 1/m under the car


def curve_envelope(v_ego, model) -> CurveEnvelope | None:
  """The curve limit's envelope along the model's path, None without a path"""
  rate = getattr(model, 'orientationRate', None)
  times, speeds, dists = np.array(model.velocity.t), np.array(model.velocity.x), np.array(model.position.x)
  if rate is None or not len(times) or not (len(rate.z) == len(speeds) == len(dists) == len(times)):
    return None
  near = (times <= CURVE_HORIZON) & (times > 0.)
  curvature = np.abs(np.array(rate.z)[near]) / np.maximum(speeds[near], 3.)
  lat_max = float(np.interp(v_ego, CURVE_LAT_BP, CURVE_LAT_V))
  return CurveEnvelope(lat_max, np.sqrt(lat_max / np.maximum(curvature, 1e-4)), dists[near], curvature,
                       abs(float(rate.z[0])) / max(float(speeds[0]), 3.))


def curve_need(v_ego, model) -> float | None:
  """m/s^2 of even braking to the tightest point on the model's path that needs slowing for, None without one"""
  env = curve_envelope(v_ego, model)
  if env is None:
    return None
  slow = env.v_ok < v_ego - CURVE_MARGIN
  if not slow.any():
    return None
  return float(-np.min((env.v_ok[slow] ** 2 - v_ego ** 2) / (2 * np.maximum(env.dists[slow], CURVE_MIN_DIST))))


def curve_accel(v_ego, model):
  """m/s^2 to slow for the bends on the model's path, None for none"""
  need = curve_need(v_ego, model)
  return None if need is None else max(-need, CURVE_FLOOR)


def curve_exit_accel(v_ego, model):
  """m/s^2 the envelope allows through and out of a bend: the least acceleration that reaches every point on the path at
  its allowed speed, by the longitudinal share the sideways accel leaves at the tightest of the bend, under the car or
  ahead (the g-g diagram's friction ellipse, Milliken & Milliken 1995: a_x/a_x,max = sqrt(1 - (a_y/a_y,max)^2)).
  Under the envelope it is positive, at it 0, over it negative. None without a path. The speed profile along a fixed
  path under a lateral-accel bound: Velenis & Tsiotras, J. Optim. Theory Appl. 2008; Lipp & Boyd, Optim. Eng. 2014"""
  env = curve_envelope(v_ego, model)
  if env is None:
    return None
  allow = float(np.min((env.v_ok ** 2 - v_ego ** 2) / (2 * np.maximum(env.dists, CURVE_MIN_DIST))))
  if allow <= 0.:
    return allow
  lat_peak = max(env.curvature_now, float(np.max(env.curvature, initial=0.))) * v_ego ** 2
  return allow * float(np.sqrt(max(1. - (lat_peak / env.lat_max) ** 2, 0.)))


class CurveLimit:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.cap = None
    self.braking = False  # on a profile: done gliding

  def reset(self):
    self.cap = None
    self.braking = False

  def update(self, v_ego, model, a_now, mode=0):
    """The cap on the request, None for none. a_now: the request it starts from; mode: MazdaPlanBrake's, a profile's
    glide-then-brake or the even braking"""
    need = curve_need(v_ego, model)
    profile = PLAN_BRAKE_PROFILES.get(mode)
    if need is None:
      target, self.braking = None, False
    elif profile is None:
      target = max(-need, CURVE_FLOOR)
    else:
      target, self.braking = profile_brake(need, profile, self.braking, CURVE_PROFILE_FLOOR)
      if not self.braking:
        target = max(target, -need)
    if target is not None:
      start = min(a_now, CURVE_RELEASE) if self.cap is None else self.cap
      self.cap = float(np.clip(target, start - CURVE_RATE_DOWN * self.dt, start + CURVE_RATE_UP * self.dt))
    elif self.cap is not None:
      self.cap += CURVE_RATE_UP * self.dt
      if self.cap >= CURVE_RELEASE:
        self.cap = None
    return self.cap


# Plan brake, the Mazda's. The model's request reads its plan about 1 s ahead, and its plans brake gently first and
# harder later: drive 9, the request was 45% of the braking its plan implied when that was gentle, 85-90% when firm,
# and a red light the plan showed from 187 m at 45 mph got -0.4 to -0.6 until 2 s later, then braking the driver
# finished. When the plan drops well under the speed now (under PLAN_BRAKE_DROP_FRAC of it, or PLAN_BRAKE_DROP_MIN
# under), it caps the request, at most PLAN_BRAKE_FLOOR, eased in and out. Standard: the braking its 6 or 10 s
# implies. Gentle glides then brakes, as drivers do (66 stops in drives 2-12: off the gas 1-5 s, then 1.1 on average,
# building): from the plan's lowest speed and how far ahead it gets there, the even braking that reaches it; under
# its profile's start it glides at PLAN_BRAKE_GLIDE_ACCEL (the car holds it on any grade, drives 8-12), from it brakes
# at a share of that, until it's under PLAN_BRAKE_GLIDE_OFF: braking a share of it, what it needs grows, and so
# does the braking, to the end, as drivers brake; down to PLAN_BRAKE_GENTLE_MIN_SPEED, the model's own end crawling.
# The profiles, tapped through on the screen: early starts at 0.8 at 70% of it, building; gentle at 1.1, all of it,
# where the driver starts (69 stops, drives 2-14: 1.1, middle half 0.84-1.45; route 34's cancels were early's braking
# at 33-36 mph, the driver coasting 4 s more); late at 1.3. glidebrake_sim, town reds: early -1.42 to -1.46 at the
# most, gentle -1.22 to -1.43 and 2.5 s later, late -1.67 to -2.14; the plan's line 50% too far at 30 mph -1.45,
# -2.09, -2.78; every red stopped at the line
# Glide at the full need, route 33's stops were 9.3 mph 10 m before the line and 3.1 s under 5 mph, the driver's
# 12.0 mph and 1.5 s (36 stops); in glidebrake_sim, which matched route 33 there, the share gets 11-12 mph and 1.6 s,
# at most -1.46 (the driver's median peak -1.57). Off, a profile or standard, tapped on the screen (MazdaPlanBrake); off,
# it's worked out at standard for the log. planbrake_sim: every red light seen early or as in drive 9 stopped at the
# line at standard (-1.1 to -2.3 against -2.9 to -3.0 and running it without), a plan that clears costs 4-9 mph more,
# a 0.5 s flicker nothing. glidebrake_sim: town reds at gentle stop at the line at -1.0 to -1.25 against -1.45 to -2.6
# by the 6 or 10 s, also with the plan's line 25-50% too far; braking for leads the same. Gliding 1 s first spared a
# 1 s flicker 2 mph, but braked 0.3-0.5 harder for leads stopping
PLAN_BRAKE_GENTLE, PLAN_BRAKE_STANDARD, PLAN_BRAKE_EARLY, PLAN_BRAKE_LATE = 1, 2, 3, 4  # MazdaPlanBrake, 0 off
PLAN_BRAKE_SHADOW = PLAN_BRAKE_STANDARD  # the mode worked out for the log while off
PLAN_BRAKE_GLIDE_ACCEL = -0.3  # m/s^2, about the car rolling with no pedal
PLAN_BRAKE_GLIDE_OFF = 0.5  # m/s^2 of even braking to the plan's lowest speed
# each profile's (start, the share of it it brakes at, by it)
PLAN_BRAKE_PROFILES = {
  PLAN_BRAKE_EARLY: (0.8, [0.8, 1.5], [0.7, 1.0]),
  PLAN_BRAKE_GENTLE: (1.1, [1.1, 1.6], [1.0, 1.0]),
  PLAN_BRAKE_LATE: (1.3, [1.3, 1.8], [1.0, 1.0]),
}
PLAN_BRAKE_GENTLE_MIN_SPEED = 1.  # m/s
PLAN_BRAKE_DROP_FRAC, PLAN_BRAKE_DROP_MIN = 0.5, 5.  # the plan's speed in 10 s: under this of ours, or m/s under
PLAN_BRAKE_MIN_SPEED = 3.  # m/s, under it the model's own stop and the MPC's leads
PLAN_BRAKE_FLOOR = -1.5  # m/s^2
PLAN_BRAKE_RATE_DOWN, PLAN_BRAKE_RATE_UP = 0.8, 0.5  # m/s^3
PLAN_BRAKE_RELEASE = 0.5  # m/s^2: released, the cap is gone once it's back up to this


def profile_brake(need: float, profile, braking: bool, floor: float) -> tuple[float, bool]:
  """A profile's target for an even braking need: gliding until the need reaches the profile's start, then its share of
  the need down to floor, braking on until the need is under PLAN_BRAKE_GLIDE_OFF. Returns (target, braking)"""
  start, share_bp, share_v = profile
  braking = need >= (PLAN_BRAKE_GLIDE_OFF if braking else start)
  if not braking:
    return PLAN_BRAKE_GLIDE_ACCEL, False
  return max(-float(np.interp(need, share_bp, share_v)) * need, floor), True


def plan_implied_accel(v_ego: float, model) -> float | None:
  """m/s^2, the braking the model's plan implies over 6 or 10 s (the firmer), None without a plan"""
  times, speeds = np.array(model.velocity.t), np.array(model.velocity.x)
  if not len(times) or len(speeds) != len(times) or times[-1] < 10.:
    return None
  return float(min((np.interp(6., times, speeds) - v_ego) / 6., (np.interp(10., times, speeds) - v_ego) / 10.))


def plan_low_point(model) -> tuple[float, float] | None:
  """the plan's lowest speed (m/s) and how far ahead it gets there (m), None without a plan"""
  speeds, positions = np.array(model.velocity.x), np.array(model.position.x)
  if not len(speeds) or len(positions) != len(speeds):
    return None
  k = int(np.argmin(speeds))
  return float(speeds[k]), float(positions[k])


def path_lat_accel(model) -> float:
  """m/s^2, the most sideways accel on the model's whole path: whether a planned slowdown is for a bend"""
  rate = getattr(model, 'orientationRate', None)
  speeds = np.array(model.velocity.x)
  if rate is None or not len(speeds) or len(rate.z) != len(speeds):
    return 0.0
  return float(np.max(np.abs(np.array(rate.z) * speeds)))


class PlanBrake:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.reset()

  def reset(self):
    self.cap = None
    self.braking = False  # gentle: done gliding

  def update(self, v_ego, model, a_now, mode):
    """The cap on the request, None for none. a_now: the request it starts from"""
    target = None
    implied = plan_implied_accel(v_ego, model)
    low = plan_low_point(model)
    profile = PLAN_BRAKE_PROFILES.get(mode)
    min_speed = PLAN_BRAKE_GENTLE_MIN_SPEED if profile else PLAN_BRAKE_MIN_SPEED
    if implied is not None and low is not None and v_ego > min_speed:
      v10 = float(np.interp(10., model.velocity.t, model.velocity.x))
      if v10 < PLAN_BRAKE_DROP_FRAC * v_ego or v10 < v_ego - PLAN_BRAKE_DROP_MIN:
        target = self.gentle(v_ego, *low, profile) if profile else max(implied, PLAN_BRAKE_FLOOR)
    if target is None:
      self.braking = False
    if target is not None:
      start = min(a_now, PLAN_BRAKE_RELEASE) if self.cap is None else self.cap
      self.cap = float(np.clip(target, start - PLAN_BRAKE_RATE_DOWN * self.dt, start + PLAN_BRAKE_RATE_UP * self.dt))
    elif self.cap is not None:
      self.cap += PLAN_BRAKE_RATE_UP * self.dt
      if self.cap >= PLAN_BRAKE_RELEASE:
        self.cap = None
    return self.cap

  def gentle(self, v_ego, v_low, d_low, profile):
    """glide, then a share of the even braking to the plan's lowest speed where it gets there"""
    need = max(v_ego ** 2 - v_low ** 2, 0.) / (2 * max(d_low, 0.5))
    target, self.braking = profile_brake(need, profile, self.braking, PLAN_BRAKE_FLOOR)
    return target


# Lead approach, the Mazda's. Closing on a car ahead, the MPC brakes early and gently and eases off into the gap, and
# the model brakes gently from ~90 m: braking from far, crawling the last 15 m (drives 9, 13, 29). Stock MRCC holds its
# speed, then brakes evenly to 4 m behind a stopped car, -1.1 (drive 29's stops, reconstructed: 20/15/11 mph at
# 40/25/15 m from 25 mph), and the driver does about the same (17 stops: 12.6 mph at 15 m, -1.3 on average). With the
# plan brake on, a car stopped or crawling (under LEAD_STOP_MOVING) that the car has been closing on for
# LEAD_STOP_CONFIRM and would reach within LEAD_APPROACH_T, with no braking needed yet, is driven up to as stock does:
# held (no braking for it by the MPC, the model or the plan brake) until the even braking
# need reaches LEAD_APPROACH_BRAKE, then braked at the need to the match point, LEAD_STOP_GAP plus the bar's time at the
# lead's speed behind it. The need is the constant-deceleration approach's, the closing speed shed over the room,
# c^2 / 2 room (Rajamani, Vehicle Dynamics and Control, 2012, ch. 6), taken LEAD_APPROACH_LAG ahead at the braking under
# way, the ramp in and the actuator's lag: at the need exactly the braking can only fall behind, and a shortfall
# compounds to the end (queue_sim: -1.8 at 5 m from 25 mph). Above the start the demand is corrected in proportion to
# the excess, LEAD_APPROACH_GAIN, a P controller on the deceleration demand. A lead braking ahead (its acceleration
# filtered over LEAD_DECEL_TAU, under -LEAD_DECEL_THRESHOLD) is the MPC's, at once: the hold mustn't stand between the
# MPC and a car braking in front, and matching its braking, a = a_lead - c^2 / 2 room, held the gap (queue_sim's exit
# ramp stopped 15 m short), while braking to where it would stop crashed when it didn't (the jam); a car slowing ahead
# is the MPC's for the same reason (queue_sim, drive 30's group: held up to, it was braked -2.1 where the MPC's early
# ramp gave -1.2). It hands back to
# the MPC while the need is over LEAD_STOP_HANDBACK, at once, re-armed under LEAD_APPROACH_REARM; a lead driving off
# releases it eased out like the plan brake. The model's braking stays when its plan stops well short of the match
# point (something before the car). Heuristics: LEAD_APPROACH_T, about the MPC's horizon, the lag, the gain, and the
# filter and threshold. queue_sim (the real MPC, the model standing in): see the commit
LEAD_STOP_V = 1.0  # m/s: the model's plan slowing under this ...
LEAD_STOP_SHORT = 6.  # m ... nearer than the match point by this: its braking stays, there's something before the car
LEAD_STOP_CONFIRM = 0.5  # s closing on it before it counts; dropping out of view for under LEAD_GONE, it holds
LEAD_STOP_MOVING = 2.0  # m/s: a car ahead faster than this is the MPC's
LEAD_STOP_GAP = 4.5  # m behind it, plus the bar's time at its speed
LEAD_STOP_HANDBACK = 2.2  # m/s^2
LEAD_STOP_HANDBACK_SPEED = 3.  # m/s, under it the last metres' noise would hand back: it brakes on, up to that
LEAD_STOP_MAX_SPEED = 40 * CV.MPH_TO_MS  # to start: faster, a stopped car at the radar's 150 m already needs over 1.1, the MPC's
LEAD_STOP_MIN_SPEED = 1.  # m/s, under it the final stop's
LEAD_STOP_RATE_DOWN = 1.2  # m/s^3: the plan brake's 0.8 took most of the room at 15 mph, late braking -3.5 at the end
LEAD_APPROACH_BRAKE = 1.1  # m/s^2 of even braking: stock's
LEAD_APPROACH_T = 12.  # s to the match point at the closing speed: nearer, the approach is this layer's
LEAD_APPROACH_REARM = 1.5  # m/s^2: handed back, it's this layer's again under this need
LEAD_APPROACH_CLOSING = 0.5  # m/s: closing slower isn't an approach
LEAD_APPROACH_GAIN = 1.  # of the need's excess over the start, braked in addition
LEAD_APPROACH_LAG = 1.  # s of closing taken off the room: the ramp in at LEAD_STOP_RATE_DOWN and the actuator
LEAD_DECEL_TAU = 0.5  # s
LEAD_DECEL_THRESHOLD = 0.3  # m/s^2: braking ahead, past the filtered acceleration's noise (queue_sim: at 0.5 a group slowing gently
                            # was held up to, then braked -2.3)


class LeadApproach:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.new_lead = NewLead(dt)
    self.lead_accel = FirstOrderFilter(0., LEAD_DECEL_TAU, dt)
    self.reset()

  def reset(self):
    self.cap = None
    self.braking = False
    self.closing_time = 0.
    self.handed_back = False
    self.model_short = False
    self.new_lead.reset()
    self.lead_accel.x = 0.

  def update(self, v_ego, lead, model, mode, a_now, t_follow):
    """The request driving up to a lead, None for none: the MPC's, the model's and the plan brake's braking raised to it,
    and capped at it. lead: the filtered LeadView. mode: the plan brake's, off for none. a_now: the request it starts
    from. t_follow: the bar's, s"""
    d = lead.dRel if lead.present else None
    if self.new_lead.update(d):
      self.closing_time, self.handed_back = 0., False
      self.lead_accel.x = lead.aLeadK
    elif d is None:
      if self.new_lead.last_d is not None:  # out of view for a moment: as it was
        return self.cap
      self.closing_time, self.handed_back = 0., False
    target = None
    if d is not None:
      closing = v_ego - lead.vLead
      self.closing_time = self.closing_time + self.dt if closing > LEAD_APPROACH_CLOSING else 0.
      match = LEAD_STOP_GAP + t_follow * lead.vLead
      if self.lead_accel.update(lead.aLeadK) < -LEAD_DECEL_THRESHOLD:  # braking ahead: the MPC's, at once
        self.cap, self.braking, self.model_short = None, False, False
        return None
      a_pred = self.cap if self.cap is not None and self.braking else 0.  # LEAD_APPROACH_LAG ahead at the braking under way
      closing_p = max(closing + a_pred * LEAD_APPROACH_LAG, 0.)
      room = max(d - match - (max(closing, 0.) + closing_p) / 2 * LEAD_APPROACH_LAG, 0.5)
      need = closing_p ** 2 / (2 * room)
      if self.handed_back:
        self.handed_back = need >= LEAD_APPROACH_REARM
      if mode and not self.handed_back and v_ego > LEAD_STOP_MIN_SPEED and lead.vLead < LEAD_STOP_MOVING and self.closing_time >= LEAD_STOP_CONFIRM and \
         (self.cap is not None or (v_ego < LEAD_STOP_MAX_SPEED and need < LEAD_APPROACH_BRAKE and room < LEAD_APPROACH_T * closing)):
        if need > LEAD_STOP_HANDBACK and v_ego > LEAD_STOP_HANDBACK_SPEED:  # the MPC's at once: it wants more than the cap allows
          self.handed_back = True
          self.cap, self.braking, self.model_short = None, False, False
          return None
        else:
          self.braking = need >= (PLAN_BRAKE_GLIDE_OFF if self.braking else LEAD_APPROACH_BRAKE)
          target = max(-need - LEAD_APPROACH_GAIN * max(need - LEAD_APPROACH_BRAKE, 0.), -LEAD_STOP_HANDBACK) if self.braking else 0.
          low = plan_low_point(model)  # stopping within its horizon
          self.model_short = low is not None and low[0] < LEAD_STOP_V and low[1] < d - match - LEAD_STOP_SHORT
    if target is None:  # released: the cap eases up and is gone at PLAN_BRAKE_RELEASE, as the plan brake's
      self.braking = self.model_short = False
      if self.cap is not None:
        self.cap += PLAN_BRAKE_RATE_UP * self.dt
        if self.cap >= PLAN_BRAKE_RELEASE:
          self.cap = None
      return self.cap
    start = min(a_now, PLAN_BRAKE_RELEASE) if self.cap is None else self.cap
    self.cap = float(np.clip(target, start - LEAD_STOP_RATE_DOWN * self.dt, start + PLAN_BRAKE_RATE_UP * self.dt))
    return self.cap


# Slow hint, the Mazda's. The driver sees what the model can't yet, a stop past its view, or a yellow light it would
# drive through, and says so with RES (MazdaLong): a glide caps the request at PLAN_BRAKE_GLIDE_ACCEL; a stop brakes
# from SLOW_HINT_STOP_START, building by SLOW_HINT_STOP_RAMP per s to PLAN_BRAKE_FLOOR, as the driver's own stops
# build (0.6, 1.1, 1.3 over their thirds, drives 2-12); eased in and out like the plan brake. For SLOW_HINT_PULL_HOLDOFF
# after a glide there's no set-speed pull: the hint said slower than the model, the pull says faster (drive 30, a jam
# resuming from a light: the model asked +0.2, the pull made it +0.6 for 8 s the moment the glide ended). The hold-off's
# length, the glide's own, is a heuristic.
# A test stop (developer only, distance+ in a race test) is the stop's braking down to TEST_STOP_STANDING, should_stop's
# own speed, and standing a request of TEST_STOP_HOLD_ACCEL with the stop flag, until MazdaLong ends it. Ended standing,
# the cap is gone at once and not eased out: the first frame after it is the launch's, flag and request, as after a
# stop the model made itself. HEURISTIC: TEST_STOP_HOLD_ACCEL is what the plan asked for standing at the held stops of
# routes 98 to 9b (medians -0.10, -0.08, -0.08), so the launch's request starts from where a stop of the model's does.
# The test launch after it replays the model: standing on an open road the model itself never asks to go (route 9c,
# mazda_long.py). In place of the model's action, its request and its stop flag, go those of the launches it made
# itself: TEST_LAUNCH_ACCEL is the median of its request at eight of them, after standing 4 to 42 s with no gas
# (routes 5f seg 8, 6e seg 9, 70 segs 3, 19, 23 and 24, 74 seg 7, 75 seg 8; at 1 s they span 0.25 to 0.58), from
# 0.5 s before the frame its stop flag dropped for good, and the flag drops on that frame here too. Past the table its
# last value stands. Only the model's action is replaced, before the boost and the pull: the MPC, cruise and the caps
# bound the request as they bound the model's, so a car ahead still holds it. No control theory in this: it is a
# test's stimulus, a recorded input played back open loop.
# HEURISTIC: the request is capped at TEST_LAUNCH_MAX meanwhile, a gentle start for a launch nothing on the road asked
# for; the model's own went on to 2 m/s^2 within 4 s. The car first rolled 0.9 to 2.1 s after the go at those
# launches, the plan asking 0.16 to 0.93 by then, 0.66 the median
SLOW_HINT_STOP_START = 0.8  # m/s^2
SLOW_HINT_STOP_RAMP = 0.2  # m/s^3
SLOW_HINT_PULL_HOLDOFF = 10.  # s
TEST_STOP_STANDING = 0.3  # m/s
TEST_STOP_HOLD_ACCEL = -0.1  # m/s^2
TEST_LAUNCH_T = [-0.5, -0.25, 0., 0.25, 0.5, 0.75, 1., 1.25, 1.5, 1.75, 2.]  # s from the model's stop flag dropping
TEST_LAUNCH_ACCEL = [-0.05, -0.01, 0.04, 0.11, 0.18, 0.26, 0.36, 0.46, 0.55, 0.70, 0.81]  # m/s^2
TEST_LAUNCH_MAX = 0.5  # m/s^2
# In race tests 7 and 8 every launch is a creep (mazda_long.py RACE_TEST_CREEP_S), the hint creep and a test launch
# there: the cap is a speed controller's request,
# proportional on the speed error, TEST_CREEP_GAIN * (TEST_CREEP_SPEED - v), bounded by TEST_CREEP_MAX. On a car that
# follows the request the speed is a first-order lag to TEST_CREEP_SPEED with the time constant 1 / TEST_CREEP_GAIN
# (Astrom and Murray, Feedback Systems, 2008, cruise control: proportional feedback on an integrator). No integral
# term: a steady error on a slope is of no matter to the test. Still a cap: under it the replay, the MPC and the other
# caps bound the request as before, so a car ahead still holds it.
# HEURISTICS: TEST_CREEP_SPEED is above the 1.75 m/s the radar silenced for the hold is given back at (opendbc
# radar_race.py EARLY_RETURN_SPEED), by as much as that is above the 1.0 m/s it is silenced under; TEST_CREEP_MAX
# is under the 0.66 the plan asked, at the median, as the car first
# rolled at the model's own launches; TEST_CREEP_GAIN's time constant of 2 s is a choice
TEST_CREEP_SPEED = 2.5  # m/s
TEST_CREEP_MAX = 0.3  # m/s^2
TEST_CREEP_GAIN = 0.5  # 1/s


class SlowHint:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.cap = None
    self.hint = "none"
    self.t = 0.
    self.since_glide = float('inf')
    self.launch_frames = 0

  def model_action(self, hint: str) -> tuple[float, bool] | None:
    """Once a cycle, in place of the model's action: its request and stop flag as replayed while a test launch runs,
    None otherwise"""
    if hint != "testLaunch":
      self.launch_frames = 0
      return None
    t = TEST_LAUNCH_T[0] + self.launch_frames * self.dt
    self.launch_frames += 1
    return float(np.interp(t, TEST_LAUNCH_T, TEST_LAUNCH_ACCEL)), t < -self.dt / 2

  def pull_held_off(self, hint: str) -> bool:
    """Once a cycle, before the pull: whether the set-speed pull is held off, during a glide and SLOW_HINT_PULL_HOLDOFF after"""
    if hint == "glide":
      self.since_glide = 0.
    elif self.since_glide < SLOW_HINT_PULL_HOLDOFF:
      self.since_glide += self.dt
    return self.since_glide < SLOW_HINT_PULL_HOLDOFF

  def update(self, hint: str, a_now: float, v_ego: float = 0., creep: bool = False) -> float | None:
    """The cap on the request for the hint, as custom.StockAcc.SlowHint, None for none. a_now: the request it starts
    from. creep: a test launch is a creep too"""
    if hint != self.hint:
      if self.hint == "testStop" and hint in ("none", "testLaunch") and v_ego < TEST_STOP_STANDING:
        self.cap = None  # the test stop's hold is over: the launch's from this frame
      self.hint, self.t = hint, 0.
    if hint in ("testLaunch", "creep"):
      self.cap = TEST_LAUNCH_MAX  # not eased in: the replay starts well under it
      if creep or hint == "creep":
        self.cap = float(np.clip(TEST_CREEP_GAIN * (TEST_CREEP_SPEED - v_ego), -TEST_CREEP_MAX, TEST_CREEP_MAX))
      return self.cap
    target = None
    if hint == "glide":
      target = PLAN_BRAKE_GLIDE_ACCEL
    elif hint == "testStop" and v_ego < TEST_STOP_STANDING:
      target = TEST_STOP_HOLD_ACCEL
    elif hint in ("stop", "testStop"):
      target = max(-(SLOW_HINT_STOP_START + SLOW_HINT_STOP_RAMP * self.t), PLAN_BRAKE_FLOOR)
      self.t += self.dt
    if target is not None:
      start = min(a_now, PLAN_BRAKE_RELEASE) if self.cap is None else self.cap
      self.cap = float(np.clip(target, start - PLAN_BRAKE_RATE_DOWN * self.dt, start + PLAN_BRAKE_RATE_UP * self.dt))
    elif self.cap is not None:
      self.cap += PLAN_BRAKE_RATE_UP * self.dt
      if self.cap >= PLAN_BRAKE_RELEASE:
        self.cap = None
    return self.cap


# Stop flag hysteresis, the Mazda's race tests 3 and 4 (MazdaRaceTest), developer only. There the stop is let go on the
# plan's first frame without the stop flag, as upstream's long control leaves its stopping state (longcontrol.py
# long_control_state_trans: no count). The flag is a bare threshold, should_stop: under 0.3 m/s and the request under
# 0.1. A request rising slowly through 0.1 chatters there: at the launch of route 9b the model's flag went go, stop,
# stop, go, go, stop, go, go, go, stop and then go for good, over 0.5 s, its raw request 0.09 to 0.11. Upstream's long
# control follows the flag from state to state; here each go is a launch begun, the radar asked back and the hold
# unlatched, and that one would have begun four times and been called off three.
# A Schmitt trigger, hysteresis switching against chatter at a threshold (Liberzon, Switching in Systems and Control,
# 2003): going is upstream's own rule, on its first frame; having gone, the flag is a stop again only once upstream's
# says so and the request going out is under STOP_AGAIN_ACCEL. Moving it is upstream's flag unchanged.
# HEURISTIC: STOP_AGAIN_ACCEL is the threshold less 0.03, wider than the 0.02 the raw request dithered over at that
# one launch. And it is read on the request going out, pulled and smoothed, not on the model's raw request the flag
# comes from, which modeld doesn't publish: there the request rose evenly, 0.10 to 0.17, through the flips. A flag
# chattering while the request going out is still under STOP_AGAIN_ACCEL passes through
STOP_AGAIN_ACCEL = 0.07  # m/s^2


class StopFlagHysteresis:
  def __init__(self):
    self.go = False

  def update(self, should_stop: bool, a_target: float) -> bool:
    """The stop flag to publish. should_stop: upstream's, a_target: the request going out with it"""
    if not should_stop:
      self.go = True
    elif a_target < STOP_AGAIN_ACCEL:
      self.go = False
    return not self.go


# Final stop, the Mazda's. The car is held once it's under 0.3 m/s or the model says it should stop, which it says at
# ~0.5 mph. Below ~2 mph the model's own request fades to -0.45..-0.25 and the car crept at ~1 mph until then: route
# 33 took 1.9-3.2 s from 3 mph to rest at three stops, ~1 s at two where the model braked firmly to the end. Under
# FINAL_STOP_SPEED, while the model asks to slow and its plan has stopped within FINAL_STOP_TIME, the request is at
# most FINAL_STOP_ACCEL, and no weaker than the braking already under way: the request doesn't rise through the last of
# a stop. A stop braked at -1.1 was let up to -0.5 at 1 mph, and the car rolled on (drive 60 at 342 s: -0.84 to -0.26,
# 1.2 s for the last 0.5 m/s). What a request gets there, drives 5f to 62, 0.6 to 1.0 m/s, no pedal: -0.5 gives -0.32,
# -0.75 gives -0.59, -1.0 gives -0.91; from 1 m/s to rest took 1.9 to 3.0 s with the request eased to about -0.5, and
# 0.9 to 1.3 s with it held near -1.0. Not rising while stopping is the stopping state's own rule, openpilot's
# (longcontrol.py: the output only falls, to stopAccel) and the Mazda's (opendbc longcontrol.py). Carried no firmer
# than FINAL_STOP_FIRMEST, the hold's own request, so one dip in the last metre can't latch a hard stop. Heuristics:
# FINAL_STOP_SPEED, FINAL_STOP_TIME and FINAL_STOP_ACCEL
FINAL_STOP_SPEED = 1.  # m/s
FINAL_STOP_TIME = 2.  # s
FINAL_STOP_PLAN_V = 0.3  # m/s, stopped
FINAL_STOP_ACCEL = -0.5  # m/s^2
FINAL_STOP_FIRMEST = -1.  # m/s^2, the Mazda's stopAccel
FINAL_STOP_MOVING = 0.05  # m/s, at rest the hold has it


def final_stop_accel(v_ego: float, model_accel: float, model, a_prev: float = 0.) -> float | None:
  """The cap on the request for the last of a stop, None for none. a_prev: the request before this one"""
  times, speeds = np.array(model.velocity.t), np.array(model.velocity.x)
  if not len(times) or len(speeds) != len(times) or not FINAL_STOP_MOVING < v_ego < FINAL_STOP_SPEED or model_accel >= 0.:
    return None
  if float(np.interp(FINAL_STOP_TIME, times, speeds)) >= FINAL_STOP_PLAN_V:
    return None
  return float(np.clip(a_prev, FINAL_STOP_FIRMEST, FINAL_STOP_ACCEL))


def longitudinal_source(chosen: int, mpc_lead: bool, model_accel: float, pulled_accel: float, cruise_accel: float,
                        glided_accel: float, caps: tuple[str, ...] = ("closing",), net_limited: bool = False) -> str:
  """custom.LongitudinalSource.Source of the planner's pick. chosen: 0 the MPC, 1 cruise, 2 the model, then caps.
  net_limited: model-led, the safety net held the MPC's braking back"""
  if chosen >= 3:
    return caps[chosen - 3]
  if chosen == 0:
    return "net" if net_limited else "lead" if mpc_lead else "cruise"
  if chosen == 1:
    return "glide" if glided_accel > cruise_accel + 1e-4 else "cruise"
  return "pull" if abs(pulled_accel - model_accel) > 1e-4 else "model"  # the set-speed pull or blend moved it
