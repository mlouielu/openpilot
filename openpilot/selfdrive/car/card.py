#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.brake_lights import BrakeLights
from openpilot.selfdrive.car.can_align import can_align_frame
from openpilot.selfdrive.car.stock_acc import StockAcc
from openpilot.selfdrive.car.mazda_fuel import MazdaFuel
from openpilot.selfdrive.car.mazda_long import (MOVING_TAKEOVER_MAX_KPH, MazdaAebReplay, MazdaLong, MazdaRadarProbe,
                                                MazdaRaceTest, MazdaStockAccMode, MazdaStopInterleave, RACE_TEST_CREEP_S)

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'radarState'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks', 'brakeLights', 'stockAcc', 'mazdaFuel'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP = CI, CI.CP
      self.RI = RI

    self.CP.alternativeExperience = 0
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CanAlignFrame", can_align_frame(self.CP))
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP)
    self.brake_lights = BrakeLights(self.CP)
    self.stock_acc = StockAcc(self.CP)
    self.mazda_fuel = MazdaFuel(self.CP)
    self.mazda_long = MazdaLong(self.CP, self.params.get("MazdaFollowBars", return_default=True))
    self.mazda_probe = MazdaRadarProbe(self.CP, self.params)
    self.mazda_aeb_replay = MazdaAebReplay(self.CP, self.params)
    self.mazda_stop_interleave = MazdaStopInterleave(self.CP, self.params)
    self.mazda_race_test = MazdaRaceTest(self.CP, self.params)
    self.mazda_stock_acc = MazdaStockAccMode(self.CP, self.params)
    self.radar_owned = False
    self.mazda_long_apply(self.CS_prev)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS = self.CI.update(can_list)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.brake_lights.update(can_list)
    self.stock_acc.update(can_list)
    self.mazda_fuel.update(can_list)
    radar = getattr(self.CI.CS, "radar", None)
    bars = self.mazda_long.bars
    self.radar_owned = bool(radar is not None and radar.owned)
    stock_op = self.mazda_stock_acc.stock_op()
    # developer only: while a race test runs, a short press of distance+ is a test stop
    self.mazda_long.update(can_list, self.sm['carControl'].enabled, self.radar_owned, CS.vEgo, CS.gasPressed,
                           stock_op, test_stop=stock_op and self.mazda_race_test.mode() != 0,
                           creep_s=RACE_TEST_CREEP_S.get(self.mazda_race_test.mode(), 0.) if stock_op else 0.)
    if self.mazda_long.bars != bars:
      self.params.put("MazdaFollowBars", self.mazda_long.bars)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, RD

  def mazda_long_apply(self, CS: car.CarState):
    # the stock radar keeps the bus until a held distance+ asks for openpilot longitudinal
    if self.mazda_long.enabled:
      # probing the PCM needs the radar driving: it keeps (or gets back) the bus while the switch is set
      probe = self.mazda_probe.on()
      self.CI.CC.radar_probe_enabled = probe
      # stock+OP: while the radar has the bus and its MRCC is engaged, openpilot's acceleration goes out behind its frames
      self.CI.CC.radar_shadow_enabled = self.mazda_stock_acc.stock_op()
      # developer only: CANCEL replays the radar's candidate AEB pulse, only with the radar silenced and nothing engaged
      self.CI.CC.aeb_replay_enabled = self.mazda_aeb_replay.on()
      # and shows the case CANCEL runs next; a tap on that onroad button plays the next CRZ_CTRL combination instead
      self.mazda_aeb_replay.set_index(self.CI.CC.aeb_replay_index)
      self.CI.CC.crz_ctrl_replay_request = self.mazda_aeb_replay.combo_request()
      # and while moving, CANCEL plays the lane departure combinations instead of the AEB pulse
      self.CI.CC.cancel_moving_enabled = self.mazda_aeb_replay.cancel_moving()
      # and shows which of them the next press plays
      self.mazda_aeb_replay.set_moving_index(self.CI.CC.moving_index)
      # developer only: with the radar silenced, stock+OP's radar frames put back between openpilot's own at its stops
      self.CI.CC.stop_interleave_variant = self.mazda_stop_interleave.variant()
      # developer only: while the radar keeps the bus, openpilot's own engaged frames behind the radar's, and from 2
      # on the radar silenced for openpilot's holds
      # (only with stock+OP switched on: the plan is openpilot's then)
      self.CI.CC.race_test_mode = self.mazda_race_test.mode() if self.mazda_stock_acc.stock_op() else 0
      self.CI.CC.radar_release_requested = probe or not self.mazda_long.want_openpilot
      self.CI.CC.moving_takeover_max_kph = MOVING_TAKEOVER_MAX_KPH
      # how far the lead is, for the cluster
      lead = self.sm['radarState'].leadOne
      fresh = self.sm.alive['radarState'] and lead.present and CS.vEgo > 1.
      self.CI.CC.lead_distance_level = self.mazda_long.lead_level(lead.dRel / CS.vEgo if fresh else None)

  def state_publish(self, CS: car.CarState, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    bl_send = messaging.new_message('brakeLights')
    bl_send.valid = CS.canValid
    bl_send.brakeLights.on = self.brake_lights.on(CS)
    bl_send.brakeLights.pressure = self.brake_lights.pressure
    self.pm.send('brakeLights', bl_send)

    sa_send = messaging.new_message('stockAcc')
    sa_send.valid = CS.canValid
    sa_send.stockAcc.available = self.stock_acc.available
    sa_send.stockAcc.active = self.stock_acc.available and CS.cruiseState.enabled
    sa_send.stockAcc.accelCmd = self.stock_acc.accel_cmd
    sa_send.stockAcc.leadDetected = self.stock_acc.lead_detected
    sa_send.stockAcc.leadDistanceBars = self.stock_acc.lead_distance_bars
    if self.mazda_long.enabled:
      sa_send.stockAcc.owner = self.mazda_long.owner(self.radar_owned)
      sa_send.stockAcc.followBars = self.mazda_long.bars
      sa_send.stockAcc.slowHint = self.mazda_long.slow_hint
      sa_send.stockAcc.slowHintLeft = self.mazda_long.hint_left
      sa_send.stockAcc.raceTest = self.mazda_race_test.mode() if self.mazda_stock_acc.stock_op() else 0
      shadow = getattr(self.CI.CC, "shadow", None)  # getattr: an opendbc without it must not crash card
      sa_send.stockAcc.radarShadowArmed = self.mazda_stock_acc.stock_op() and shadow is not None
      sa_send.stockAcc.radarShadow = bool(getattr(shadow, "active", False))
      sa_send.stockAcc.radarShadowPriority = bool(getattr(shadow, "radar_priority", False))
      share = getattr(shadow, "pcm_share", None)
      sa_send.stockAcc.radarShadowPcmShare = -1. if share is None else share
      sa_send.stockAcc.sbsOff = bool(getattr(self.CI.CS, "sbs_off", False))
    self.pm.send('stockAcc', sa_send)

    # the trip average changes once a minute, 10 Hz is plenty
    if self.mazda_fuel.enabled and self.sm.frame % 10 == 0:
      mf_send = messaging.new_message('mazdaFuel')
      mf_send.valid = CS.canValid
      mf_send.mazdaFuel.tripAvgMpg = self.mazda_fuel.trip_avg_mpg
      mf_send.mazdaFuel.driveAvgMpg = self.mazda_fuel.drive_avg_mpg
      mf_send.mazdaFuel.peekCount = self.mazda_fuel.peek_count
      self.pm.send('mazdaFuel', mf_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.mazda_long_apply(CS)
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def step(self):
    CS, RD = self.state_update()

    self.state_publish(CS, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
