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
PULL_LEAD_GAP_BP, PULL_LEAD_GAP_W = [2.5, 4.0], [0., 1.]  # s to the lead
PULL_BRAKE_BP, PULL_BRAKE_W = [-0.4, -0.15], [0., 1.]  # m/s^2 the model asks for
PULL_HARD_DROP = 3.  # m/s planned slowdown, or
PULL_HARD_BRAKE = -0.5  # m/s^2 model request: let go at once
PULL_W_RISE, PULL_W_FALL = 0.4, 2.0  # how fast the weight may change, per s
PULL_SLOWDOWN_W = 0.5  # a plan or brake weight under this is a slowdown: the weight rises again only after ...
PULL_CLEAR_TIME = 1.5  # ... s without one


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
  return min(float(np.interp(v_cruise - v_ego, PULL_GAP_BP, PULL_GAP_V)), float(np.interp(v_ego, PULL_SPEED_BP, PULL_SPEED_V)))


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
  def glide(a_cruise, v_ego, v_cruise):
    """The cruise request over the set speed, no harder than the stock MRCC's"""
    return max(a_cruise, stock_overspeed_accel(v_ego, v_cruise)) if v_ego > v_cruise else a_cruise

  def _update_weight(self, output_a_target_e2e, v_ego, model, w_lead=1.0):
    drop = planned_drop(v_ego, model)
    stop = model.action.shouldStop
    w_plan = float(np.interp(drop, PULL_PLAN_DROP_BP, PULL_PLAN_DROP_W))
    w_brake = float(np.interp(output_a_target_e2e, PULL_BRAKE_BP, PULL_BRAKE_W))

    self.clear_time = 0.0 if stop or min(w_plan, w_brake) < PULL_SLOWDOWN_W else self.clear_time + self.dt
    if stop or drop >= PULL_HARD_DROP or output_a_target_e2e <= PULL_HARD_BRAKE:
      self.w = 0.0
    else:
      rise = PULL_W_RISE * self.dt if self.clear_time >= PULL_CLEAR_TIME else 0.0
      self.w = float(np.clip(min(w_plan, w_brake, w_lead), self.w - PULL_W_FALL * self.dt, self.w + rise))

  def update(self, output_a_target_e2e, a_cruise, v_ego, v_cruise, lead_d, model):
    """The model's request blended toward the stock MRCC's. lead_d: m to the lead, None for none"""
    w_lead = float(np.interp(lead_d / max(v_ego, 1.), PULL_LEAD_GAP_BP, PULL_LEAD_GAP_W)) if lead_d is not None else 1.0
    self._update_weight(output_a_target_e2e, v_ego, model, w_lead)
    target = min(a_cruise, stock_cruise_accel(v_ego, v_cruise))
    return output_a_target_e2e + self.w * max(target - output_a_target_e2e, 0.0)


class SetSpeedBlend(SetSpeedPull):
  """Blended, the Mazda's other way: the MPC (leads, at the bar's following time) and cruise (the stock curve under
  the set speed) drive, and the model's request takes over only as far as it plans a slowdown, with the pull's weight
  without its lead fade, so the model's own distance to a lead doesn't count:
    acc = min(mpc, cruise target)
    request = acc - (1 - w) * max(acc - model, 0)"""
  def update(self, output_a_target_e2e, a_cruise, v_ego, v_cruise, a_mpc, model):
    self._update_weight(output_a_target_e2e, v_ego, model)
    target = min(a_cruise, stock_cruise_accel(v_ego, v_cruise)) if v_ego < v_cruise else a_cruise
    acc = min(a_mpc, target)
    return acc - (1. - self.w) * max(acc - output_a_target_e2e, 0.0)


def longitudinal_source(chosen: int, mpc_lead: bool, model_accel: float, pulled_accel: float, cruise_accel: float,
                        glided_accel: float) -> str:
  """custom.LongitudinalSource.Source of the planner's pick. chosen: 0 the MPC, 1 cruise, 2 the model"""
  if chosen == 0:
    return "lead" if mpc_lead else "cruise"
  if chosen == 1:
    return "glide" if glided_accel > cruise_accel + 1e-4 else "cruise"
  return "pull" if abs(pulled_accel - model_accel) > 1e-4 else "model"  # the set-speed pull or blend moved it
