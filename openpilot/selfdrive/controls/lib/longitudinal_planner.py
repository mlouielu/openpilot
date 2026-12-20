#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import BLEND_FOLLOW_MARGIN, CATCHUP_LEAD_GAP, CATCHUP_MIN_GRADE, DEADBAND_MPC_BIAS, AccelBoost, CatchUp, \
  ClosingGlide, CurveLimit, CutInSoftening, GapDeadband, GradeEstimate, LeadApproach, LeadSmoothing, LeadSpeedFilter, OutputSmoother, RadarView, \
  SetSpeedBlend, PLAN_BRAKE_SHADOW, PlanBrake, SafetyNet, SlowHint, StopFlagHysteresis, final_stop_accel, SetSpeedLowered, SetSpeedPull, StoppedLeadMemory, \
  bend_entry_floor, bend_floor, lead_braking, longitudinal_source, model_pull, mpc_headway, path_lat_accel, plan_implied_accel
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.selfdrive.car.mazda_long import LONG_MODE_MODEL, STOP_DISTANCE_M, MazdaBlended, MazdaFollowBars, MazdaLongMode, MazdaPlanBrake, \
                                             MazdaRaceTest, MazdaStockAccMode, RACE_TEST_CREEP_S, RACE_TEST_FIRST_FRAME, follow_time

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    # the Mazda: on an open road the set speed lifts the model's acceleration to its stock MRCC's
    self.set_speed_pull = SetSpeedPull() if CP.brand == "mazda" and CP.openpilotLongitudinalControl else None
    # or blended in its place, switched on the screen
    self.set_speed_blend = SetSpeedBlend()
    self.mazda_blended = MazdaBlended(CP, Params())
    self.blended = False
    # or model-led, switched on the screen: the model drives, the MPC a safety net, in place of the lead layers below
    self.mazda_long_mode = MazdaLongMode(CP, Params())
    self.model_led = False
    self.safety_net = SafetyNet() if CP.brand == "mazda" and CP.openpilotLongitudinalControl else None
    # and its leads: braking softened for a cut-in with time to spare, a glide for one it's closing in on at highway speed
    mazda_long = self.set_speed_pull is not None
    self.cut_in = CutInSoftening() if mazda_long else None
    self.lead_smoothing = LeadSmoothing() if mazda_long else None
    self.lead_speed = LeadSpeedFilter() if mazda_long else None  # the MPC sees the camera's lead speed filtered
    self.gap_deadband = GapDeadband() if mazda_long else None  # and holds at the bar's gap instead of answering its noise
    self.stopped_lead = StoppedLeadMemory() if mazda_long else None  # and doesn't pull away when a stopped lead flickers out
    self.closing_glide = ClosingGlide() if mazda_long else None
    self.curve_limit = CurveLimit() if mazda_long else None  # and slows early for a bend ahead, e.g. an exit ramp
    self.plan_brake = PlanBrake() if mazda_long else None  # and, switched on the screen, for a stop the model's plan shows
    self.lead_approach = LeadApproach() if mazda_long else None  # and up to a car ahead, as stock does
    self.mazda_plan_brake = MazdaPlanBrake(CP, Params())
    self.final_stop = mazda_long  # and brakes on through the last of a stop instead of creeping to the hold
    self.slow_hint = SlowHint() if mazda_long else None  # and glides or stops when the driver hints at it with RES
    # developer only, race tests 3 and 4: the launch is on the first frame without the stop flag, so it mustn't chatter
    self.stop_hysteresis = StopFlagHysteresis()
    self.mazda_race_test = MazdaRaceTest(CP, Params())
    self.mazda_stock_acc = MazdaStockAccMode(CP, Params())
    self.plan_brake_log = (0, float('nan'), float('nan'), 0.)  # mode, cap, implied, path sideways accel
    self.set_lowered = SetSpeedLowered()  # and slows as upstream does when the driver lowers the set speed
    # and the request changes no faster than its stock MRCC's, across the switches between them
    self.smoother = OutputSmoother() if mazda_long else None
    self.grade = GradeEstimate()  # uphill, the set-speed pull and blend ask for no more than its stock MRCC
    self.catch_up = CatchUp()  # and it holds the set speed up a hill instead of settling under it
    self.long_source = ("model", 0., 0., 0., 0., 0.)  # what the pick came from, for longitudinalSource
    self.curve_speed = CurveSpeed(dt)
    self.mazda_follow = MazdaFollowBars(CP, Params())

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      if self.set_speed_pull is not None:
        self.set_speed_pull.reset()
        self.set_speed_blend.reset()
      if self.cut_in is not None:
        self.cut_in.reset()
        for part in (self.lead_smoothing, self.lead_speed, self.gap_deadband, self.stopped_lead):
          if part is not None:
            part.reset()
      if self.closing_glide is not None:
        self.closing_glide.reset()
        self.curve_limit.reset()
        self.plan_brake.reset()
        self.lead_approach.reset()
        self.safety_net.reset()
      if self.smoother is not None:
        self.smoother.reset(self.output_a_target)
        self.catch_up.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    # the Mazda follows its stock distance bars, and stops nearer like the stock radar
    bars = self.mazda_follow.bars()
    t_follow = follow_time(bars) if bars is not None else None
    stop_distance = STOP_DISTANCE_M if bars is not None else None
    # the MPC aims a little farther than the bar: with the camera's noise it settles nearer than it aims
    t_follow_mpc = t_follow + DEADBAND_MPC_BIAS if t_follow is not None and self.gap_deadband is not None else t_follow
    radar = sm['radarState']
    if self.lead_speed is not None:
      radar = RadarView(radar, self.lead_speed.update(radar.leadOne, v_ego))
    model_led = self.mazda_long_mode.mode() == LONG_MODE_MODEL
    if model_led and t_follow_mpc is not None and radar.leadOne.present:  # closing on a car, the MPC aims at the gap it will need
      t_follow_mpc = mpc_headway(t_follow_mpc, v_ego - radar.leadOne.vLead, radar.leadOne.vLead)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], radar, personality=personality, t_follow=t_follow_mpc, stop_distance=stop_distance)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, t_follow=t_follow_mpc, stop_distance=stop_distance)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    mpc_lead = self.mpc.source in (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1, LongitudinalPlanSource.lead2)
    t_follow_now = t_follow if t_follow is not None else follow_time(4)
    if model_led != self.model_led:  # switched: the layers coming in start fresh
      self.model_led = model_led
      for part in (self.cut_in, self.lead_smoothing, self.gap_deadband, self.closing_glide, self.safety_net, self.set_speed_pull, self.set_speed_blend):
        if part is not None:
          part.reset()
    net_limited = False
    if model_led:
      output_a_target_mpc = self.safety_net.update(output_a_target_mpc, mpc_lead, v_ego, radar.leadOne, t_follow_now)
      net_limited = self.safety_net.limited
    elif self.cut_in is not None:
      output_a_target_mpc = self.cut_in.update(output_a_target_mpc, mpc_lead, v_ego, radar.leadOne)
      if self.lead_smoothing is not None:
        output_a_target_mpc = self.lead_smoothing.update(output_a_target_mpc, mpc_lead, v_ego, radar.leadOne, t_follow_now)
      if self.gap_deadband is not None:
        output_a_target_mpc = self.gap_deadband.update(output_a_target_mpc, mpc_lead, v_ego, radar.leadOne, t_follow_now)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    replay = self.slow_hint.model_action(str(sm['stockAcc'].slowHint)) if self.slow_hint is not None else None
    if replay is not None:  # a test launch: the request and stop flag of a launch the model made, in place of its own
      output_a_target_e2e, output_should_stop_e2e = replay[0] + curve_offset, replay[1]
    curve_cap = self.curve_limit.update(v_ego, sm['modelV2'], a_prev, self.mazda_plan_brake.mode()) if self.curve_limit is not None else None
    entry = None  # model-led, the curve cap as a floor into a bend

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    a_cruise_unglided = self.a_cruise
    grade, catch_up = 0., 0.
    if self.set_speed_pull is not None:
      orientation = sm['carControl'].orientationNED
      grade = self.grade.update(orientation[1] if len(orientation) == 3 else None, v_ego)
      lead = sm['radarState'].leadOne
      lead_near = lead.present and lead.dRel < CATCHUP_LEAD_GAP * v_ego
      weight = (self.set_speed_blend if self.blended else self.set_speed_pull).w  # last cycle's: no slowdown
      catch_up = self.catch_up.update(v_ego, v_cruise, weight >= 0.5 and not lead_near and grade > CATCHUP_MIN_GRADE and
                                      not sm['controlsState'].forceDecel)
      # the Mazda glides over the set speed like its stock MRCC, on a descent; not when the driver just lowered it
      if not self.set_lowered.update(v_cruise, v_ego) and not sm['controlsState'].forceDecel:
        self.a_cruise = self.set_speed_pull.glide(self.a_cruise, v_ego, v_cruise, grade)
    a_cruise = self.a_cruise + catch_up  # the planner's state stays without the catch-up
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    output_a_target_unpulled = output_a_target_e2e
    unpulled = output_a_target_e2e  # what the request is held to after a glide hint: model-led, the floored request
    if self.set_speed_pull is not None:
      blended = self.mazda_blended.on()
      if blended != self.blended:  # switched: the one coming in starts from the model's request and builds up
        self.blended = blended
        self.set_speed_pull.reset()
        self.set_speed_blend.reset()
      if model_led:  # the model's request, no lower than the curve envelope into and in a bend, under the set speed, lifted toward the stock pull as it agrees
        lead = sm['radarState'].leadOne
        lead_d = lead.dRel if lead.present else None
        entry = bend_entry_floor(v_ego, sm['modelV2'], curve_cap, lead_d)
        if entry is not None:
          output_a_target_e2e = max(output_a_target_e2e, entry)
        output_a_target_e2e = bend_floor(output_a_target_e2e, a_cruise, v_ego, v_cruise, sm['modelV2'], lead_d, grade, catch_up)
        unpulled = output_a_target_e2e
        output_a_target_e2e = model_pull(output_a_target_e2e, a_cruise, v_ego, v_cruise, lead, grade, catch_up, sm['modelV2'], t_follow_now)
      elif blended:
        lead = sm['radarState'].leadOne
        following = lead.present and lead.dRel > ((t_follow if t_follow is not None else follow_time(4)) + BLEND_FOLLOW_MARGIN) * v_ego
        output_a_target_e2e = self.set_speed_blend.update(output_a_target_e2e, a_cruise, v_ego, v_cruise,
                                                          output_a_target_mpc, sm['modelV2'], grade, catch_up, following)
      else:
        lead = sm['radarState'].leadOne
        output_a_target_e2e = self.set_speed_pull.update(output_a_target_e2e, a_cruise, v_ego, v_cruise,
                                                         lead.dRel if lead.present else None, sm['modelV2'], grade, catch_up)
      if self.slow_hint is not None and self.slow_hint.pull_held_off(str(sm['stockAcc'].slowHint)):
        output_a_target_e2e = unpulled  # the driver asked for slower than the model: no pull for a while
    lead_cap = lead_cap_model = None  # the lead approach's: held, then braked evenly, as stock does
    if self.lead_approach is not None:
      lead_cap = self.lead_approach.update(v_ego, radar.leadOne, sm['modelV2'], self.mazda_plan_brake.mode(), a_prev, t_follow_now)
      if lead_cap is not None:
        output_a_target_mpc = max(output_a_target_mpc, lead_cap)
        if self.lead_approach.model_short:  # the model's plan stops before the car: its braking is for that
          lead_cap_model = None
        else:
          output_a_target_e2e = max(output_a_target_e2e, lead_cap)
          lead_cap_model = lead_cap

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]
    caps: list[str] = []
    if self.closing_glide is not None and not model_led:  # model-led, the safety net is the lead's limit
      cap = self.closing_glide.update(v_ego, sm['radarState'].leadOne, t_follow_now, a_prev)
      if cap is not None:
        candidates.append((cap, LongitudinalPlanSource.lead0, False))
        caps.append("closing")
    if self.stopped_lead is not None:
      cap = self.stopped_lead.update(sm['radarState'].leadOne, v_ego)
      if cap is not None:
        candidates.append((cap, LongitudinalPlanSource.lead0, False))
        caps.append("lead")
    if lead_cap is not None:
      candidates.append((lead_cap, LongitudinalPlanSource.lead0, False))
      caps.append("plan")
    if curve_cap is not None:
      candidates.append((curve_cap, LongitudinalPlanSource.e2e, False))
      caps.append("curve")
    if self.plan_brake is not None:
      mode = self.mazda_plan_brake.mode()
      if mode != self.plan_brake_log[0]:  # switched: it eases in from the request now, not from the log's cap
        self.plan_brake.reset()
      cap = self.plan_brake.update(v_ego, sm['modelV2'], a_prev, mode or PLAN_BRAKE_SHADOW)
      if mode and cap is not None:  # into a bend, the plan's braking is the bend's; up to a car, no lower than the approach's
        floors = [f for f in (entry, lead_cap_model) if f is not None]
        candidates.append((max(cap, *floors) if floors else cap, LongitudinalPlanSource.e2e, False))
        caps.append("plan")
      implied = plan_implied_accel(v_ego, sm['modelV2'])
      self.plan_brake_log = (mode, cap if cap is not None else float('nan'), implied if implied is not None else float('nan'),
                             path_lat_accel(sm['modelV2']))
    if self.slow_hint is not None:
      cap = self.slow_hint.update(str(sm['stockAcc'].slowHint), a_prev, v_ego, self.mazda_race_test.mode() in RACE_TEST_CREEP_S)
      if cap is not None:
        candidates.append((cap, LongitudinalPlanSource.e2e, should_stop(v_ego, cap)))
        caps.append("hint")
    if self.final_stop:
      cap = final_stop_accel(v_ego, output_a_target_unpulled, sm['modelV2'], a_prev)
      if cap is not None:
        candidates.append((cap, LongitudinalPlanSource.e2e, False))
        caps.append("stop")

    chosen = min(range(len(candidates)), key=lambda i: candidates[i][0])
    self.long_source = (longitudinal_source(chosen, mpc_lead, output_a_target_unpulled, output_a_target_e2e, a_cruise_unglided, a_cruise,
                                            tuple(caps), net_limited),
                        output_a_target_unpulled, output_a_target_e2e, a_cruise_unglided, a_cruise, output_a_target_mpc)
    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    if self.smoother is not None:
      self.output_a_target = self.smoother.update(float(self.output_a_target), v_ego,
                                                  emergency=self.fcw or lead_braking(radar.leadOne, v_ego))
    steady_stop = self.stop_hysteresis.update(self.output_should_stop, float(self.output_a_target))
    if self.mazda_race_test.mode() in RACE_TEST_FIRST_FRAME and self.mazda_stock_acc.stock_op():
      self.output_should_stop = steady_stop

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    # the Mazda's: which request set the acceleration, the set-speed pull and glide included
    if self.set_speed_pull is not None:
      src_send = messaging.new_message('longitudinalSource')
      src_send.valid = plan_send.valid
      source = src_send.longitudinalSource
      source.source, *accels = self.long_source
      source.modelAccel, source.pulledAccel, source.cruiseAccel, source.glidedAccel, source.mpcAccel = (float(a) for a in accels)
      source.blended = self.blended
      source.longMode = LONG_MODE_MODEL if self.model_led else 0
      source.planBrakeMode, source.planBrakeAccel, source.planImpliedAccel, source.pathLatAccel = self.plan_brake_log
      pm.send('longitudinalSource', src_send)
