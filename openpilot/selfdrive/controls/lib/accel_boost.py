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
# and the planner takes the lowest of the MPC, cruise and the model. With no lead and no slowdown in the model's plan,
# its request is raised to what the CX-5's own MRCC asks for that far under the set speed at that speed
# (59 min of stock MRCC, no lead, no pedals). Every slowdown the model plans stays the model's.
# the stock MRCC's median ACCEL_CMD by how far under the set speed it is ...
PULL_GAP_BP = [x * CV.MPH_TO_MS for x in (1.5, 2.5, 4., 6.5, 10., 16., 30.)]
PULL_GAP_V = [0.29, 0.37, 0.43, 0.53, 0.59, 0.78, 0.93]
# ... and no more than its p90 at that speed, more than 5 mph under
PULL_SPEED_BP = [x * CV.MPH_TO_MS for x in (10., 25., 35., 45., 55., 70.)]
PULL_SPEED_V = [1.46, 1.05, 0.83, 0.64, 0.57, 0.53]
PULL_MIN_GAP = 1. * CV.MPH_TO_MS  # within this of the set speed, cruise holds it
PULL_SLOWDOWN_HORIZON = 5.  # s of the model's planned speed
PULL_SLOWDOWN_MARGIN = 1.  # m/s: a plan dropping more than this is a slowdown, the model's to make
PULL_MODEL_SLOWING = -0.1  # m/s^2: a model asking for this or less wants to slow
PULL_OPEN_ROAD_TIME = 1.  # s the road must look open before the pull starts
PULL_JERK = 1.  # m/s^3, how fast the pull builds up; it drops at once


# Over the set speed, e.g. on a descent, the stock MRCC lets the car glide 2 to 3 mph over before it slows it, and
# slows it the more the further over: its median ACCEL_CMD by how far over the set speed (same drives). Upstream
# cruise asks for its -0.5 floor from about 1 mph over, so it brakes on every descent
GLIDE_OVER_BP = [x * CV.MPH_TO_MS for x in (0.5, 1.5, 2.5, 4., 6.5)]
GLIDE_OVER_V = [-0.01, -0.10, -0.17, -0.34, -0.50]


def stock_overspeed_accel(v_ego: float, v_cruise: float) -> float:
  """What the stock MRCC asks for this far over the set speed"""
  return float(np.interp(v_ego - v_cruise, GLIDE_OVER_BP, GLIDE_OVER_V))


def stock_cruise_accel(v_ego: float, v_cruise: float) -> float:
  """What the stock MRCC asks for this far under the set speed, at this speed"""
  gap = v_cruise - v_ego
  if gap < PULL_MIN_GAP:
    return 0.
  return min(float(np.interp(gap, PULL_GAP_BP, PULL_GAP_V)), float(np.interp(v_ego, PULL_SPEED_BP, PULL_SPEED_V)))


class SetSpeedPull:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.pull = 0.0
    self.open_time = 0.0

  def reset(self):
    self.pull = 0.0
    self.open_time = 0.0

  @staticmethod
  def glide(a_cruise, v_ego, v_cruise):
    """The cruise request over the set speed, no harder than the stock MRCC's"""
    return max(a_cruise, stock_overspeed_accel(v_ego, v_cruise)) if v_ego > v_cruise else a_cruise

  def update(self, output_a_target_e2e, a_cruise, v_ego, v_cruise, lead, model):
    times = np.array(model.velocity.t)
    speeds = np.array(model.velocity.x)
    planned_min = float(np.min(speeds[times <= PULL_SLOWDOWN_HORIZON])) if len(times) and len(times) == len(speeds) else 0.0
    slowing = planned_min < v_ego - PULL_SLOWDOWN_MARGIN or model.action.shouldStop or output_a_target_e2e <= PULL_MODEL_SLOWING

    self.open_time = self.open_time + self.dt if not (lead or slowing) else 0.0
    if self.open_time < PULL_OPEN_ROAD_TIME:
      self.pull = 0.0
      return output_a_target_e2e
    target = min(a_cruise, stock_cruise_accel(v_ego, v_cruise))
    self.pull = target if target < self.pull else min(target, self.pull + PULL_JERK * self.dt)
    return max(output_a_target_e2e, self.pull)


def longitudinal_source(chosen: int, mpc_lead: bool, model_accel: float, pulled_accel: float, cruise_accel: float,
                        glided_accel: float) -> str:
  """custom.LongitudinalSource.Source of the planner's pick. chosen: 0 the MPC, 1 cruise, 2 the model"""
  if chosen == 0:
    return "lead" if mpc_lead else "cruise"
  if chosen == 1:
    return "glide" if glided_accel > cruise_accel + 1e-4 else "cruise"
  return "pull" if pulled_accel > model_accel + 1e-4 else "model"
