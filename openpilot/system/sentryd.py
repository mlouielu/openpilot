#!/usr/bin/env python3
"""Sentry mode: record a short clip when someone moves the parked car.

Once the engine has been off for the arming delay, the accelerometer is checked at 10 Hz. Sustained motion sets
SentryRecordingUntil to the clip's end, and until then the manager keeps camerad, encoderd, loggerd and micd running
like police recording does. The clip ends on time even if sentryd dies.
The cameras are off until then, so a clip starts a second or two after the motion did.

Motion detection is ported from StarPilot's sentry_mode/policy.py (MIT): a change in the acceleration magnitude
above the sensitivity between samples is one trigger, and WARNING_COUNT triggers within WINDOW_S is an event.

It also keeps SentryPowerLog: the car voltage, the comma's energy budget and its draw every hour and when the comma
shuts itself down. Nothing else records them with the engine off, and the params survive the shutdown.
"""
import datetime
import math
import signal
import time
from collections import deque
from dataclasses import dataclass

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.system.loggerd.preserve import preserve_current_segment

DT = 0.1
MAX_SAMPLE_AGE_S = 0.5
WARNING_COUNT = 10
WINDOW_S = 60.
PRESERVE_AFTER_S = 5.  # loggerd's segment exists by then
COOLDOWN_S = 10.  # the device settles after the cameras and fan stop
MAX_EVENTS = 100
POWER_LOG_INTERVAL_S = 3600.
POWER_LOG_LEN = 48

# the settings page's choices, its params hold the index
CLIP_LENGTHS_S = (15., 30., 60.)
SENSITIVITIES = (0.08, 0.04, 0.02)  # low, medium, high; m/s^2
ARM_DELAYS_S = (30., 90., 180., 300.)
CLIPS_PER_HOUR = (5, 10, 20)


@dataclass(frozen=True)
class SentrySettings:
  clip_s: float = CLIP_LENGTHS_S[1]
  sensitivity: float = SENSITIVITIES[1]
  arm_delay_s: float = ARM_DELAYS_S[1]
  clips_per_hour: int = CLIPS_PER_HOUR[1]

  @staticmethod
  def from_params(params: Params) -> 'SentrySettings':
    def choice(key: str, options: tuple):
      idx = params.get(key, return_default=True) or 0
      return options[min(max(idx, 0), len(options) - 1)]
    return SentrySettings(choice("SentryClipLength", CLIP_LENGTHS_S), choice("SentrySensitivity", SENSITIVITIES),
                          choice("SentryArmDelay", ARM_DELAYS_S), choice("SentryClipsPerHour", CLIPS_PER_HOUR))


class MotionDetector:
  def __init__(self, sensitivity: float = SENSITIVITIES[1]):
    self.sensitivity = sensitivity
    self.reset()

  def reset(self) -> None:
    self._prev_magnitude: float | None = None
    self._triggers: deque[tuple[float, float]] = deque()  # (time, change in magnitude)
    self.last_event: dict | None = None

  def update(self, t: float, accel: tuple[float, float, float]) -> bool:
    """True when the motion adds up to an event; last_event then says what it was"""
    magnitude = math.hypot(*accel)
    prev, self._prev_magnitude = self._prev_magnitude, magnitude
    if prev is None or abs(magnitude - prev) <= self.sensitivity:
      return False

    self._triggers.append((t, abs(magnitude - prev)))
    while self._triggers and t - self._triggers[0][0] > WINDOW_S:
      self._triggers.popleft()
    if len(self._triggers) >= WARNING_COUNT:
      # a firm bump is a high peak over a short window, wind or a passing truck just clears the threshold for longer
      self.last_event = {"peak": round(max(d for _, d in self._triggers), 3), "triggers": len(self._triggers),
                         "window_s": round(t - self._triggers[0][0], 1), "sensitivity": self.sensitivity}
      self._triggers.clear()
      return True
    return False


class Sentry:
  def __init__(self, settings: SentrySettings | None = None):
    self.settings = settings or SentrySettings()
    self.motion = MotionDetector(self.settings.sensitivity)
    self.armed_since: float | None = None
    self.recording_until: float | None = None
    self.quiet_until = 0.
    self.clip_starts: deque[float] = deque()
    self.state = "off"  # off, no sensor, arming, armed or recording; SentryState for ssh and the home screen
    self.trigger: dict | None = None  # what started the last clip

  def set_settings(self, settings: SentrySettings) -> None:
    self.settings = settings
    self.motion.sensitivity = settings.sensitivity

  @property
  def recording(self) -> bool:
    return self.recording_until is not None

  @property
  def arms_at(self) -> float | None:
    return self.armed_since + self.settings.arm_delay_s if self.armed_since is not None else None

  def update(self, t: float, parked: bool, accel: tuple[float, float, float] | None) -> bool:
    """parked: enabled, engine off, offroad and not police recording. accel: None when stale. True when a clip starts"""
    clip_started = self._update(t, parked, accel)
    if self.recording:
      self.state = "recording"
    elif not parked:
      self.state = "off"
    elif accel is None:
      self.state = "no sensor"
    else:
      self.state = "arming" if t < (self.arms_at or 0.) else "armed"
    return clip_started

  def _update(self, t: float, parked: bool, accel: tuple[float, float, float] | None) -> bool:
    if self.recording_until is not None and t >= self.recording_until:
      self.recording_until = None
      self.quiet_until = t + COOLDOWN_S

    if not parked or accel is None:
      self.armed_since = None
      self.motion.reset()
      return False
    if self.armed_since is None:
      self.armed_since = t
    if t - self.armed_since < self.settings.arm_delay_s or self.recording or t < self.quiet_until:
      self.motion.reset()
      return False

    if not self.motion.update(t, accel):
      return False
    while self.clip_starts and t - self.clip_starts[0] > 3600.:
      self.clip_starts.popleft()
    if len(self.clip_starts) >= self.settings.clips_per_hour:
      return False
    self.clip_starts.append(t)
    self.recording_until = t + self.settings.clip_s
    self.trigger = self.motion.last_event
    return True


def power_sample(wall_time: int, voltage_mV: int, budget_uWh: int, draw_W: float, ignition: bool, shutdown: bool = False) -> dict:
  """One SentryPowerLog entry: car voltage, the comma's energy budget left on the car battery and its draw"""
  return {"time": wall_time, "voltage": round(voltage_mV / 1e3, 2), "budget_wh": round(budget_uWh / 1e6, 1),
          "draw_w": round(draw_W, 2), "ignition": ignition, "shutdown": shutdown}


def main():
  params = Params()
  sm = messaging.SubMaster(['accelerometer', 'deviceState', 'pandaStates', 'peripheralState'])
  rk = Ratekeeper(1. / DT, print_delay_threshold=None)
  sentry = Sentry()
  accel_t = 0.
  clip_t: float | None = None
  clip_time = 0
  preserved = False
  clip_trigger: dict | None = None
  state_prev: tuple[str, float | None] | None = None
  settings_t = 0.
  power_log_t: float | None = None
  shutdown_logged = False
  ignition = False

  def log_power(shutdown: bool) -> None:
    nonlocal power_log_t, shutdown_logged
    if not (sm.seen['deviceState'] and sm.seen['peripheralState']):
      return
    power_log_t, shutdown_logged = time.monotonic(), shutdown
    ds = sm['deviceState']
    sample = power_sample(int(datetime.datetime.now().timestamp()), sm['peripheralState'].voltage,
                          ds.carBatteryCapacityUwh, ds.powerDrawW, ignition, shutdown)
    params.put("SentryPowerLog", ((params.get("SentryPowerLog") or []) + [sample])[-POWER_LOG_LEN:], block=True)

  # the manager may stop us before the loop sees DoShutdown
  def on_stop(signum, frame):
    if params.get_bool("DoShutdown") and not shutdown_logged:
      log_power(True)
    raise KeyboardInterrupt
  signal.signal(signal.SIGINT, on_stop)
  signal.signal(signal.SIGTERM, on_stop)

  while True:
    sm.update(0)
    t = time.monotonic()
    ignition = any(ps.ignitionLine or ps.ignitionCan for ps in sm['pandaStates'])

    if t - settings_t > 1.:
      settings_t = t
      sentry.set_settings(SentrySettings.from_params(params))

      # hourly, and once more when the comma shuts itself down, so the morning after shows how the night went
      shutdown = params.get_bool("DoShutdown")
      if power_log_t is None or t - power_log_t >= POWER_LOG_INTERVAL_S or (shutdown and not shutdown_logged):
        log_power(shutdown)

    parked = params.get_bool("SentryMode") and not ignition and not sm['deviceState'].started and \
             not params.get_bool("PoliceRecording")
    if sm.updated['accelerometer']:
      accel_t = t
    v = sm['accelerometer'].acceleration.v
    accel = (v[0], v[1], v[2]) if t - accel_t < MAX_SAMPLE_AGE_S and len(v) == 3 else None

    if sentry.update(t, parked, accel):
      params.put("SentryRecordingUntil", sentry.recording_until)
      # wall time, for the event list
      clip_t, clip_time, preserved = t, int(datetime.datetime.now().timestamp()), False
      clip_trigger = sentry.trigger

    # only on changes; arms_at is monotonic time, for the home screen's countdown
    if (sentry.state, sentry.arms_at) != state_prev:
      state_prev = (sentry.state, sentry.arms_at)
      params.put("SentryState", {"state": sentry.state, "arms_at": sentry.arms_at})

    if clip_t is not None:
      if not preserved and t - clip_t > PRESERVE_AFTER_S:
        # keeps the deleter off the clip
        preserve_current_segment()
        preserved = True
      if not sentry.recording:
        events = params.get("SentryEvents") or []
        events.append({"time": clip_time, "route": params.get("CurrentRoute") or "", **(clip_trigger or {})})
        params.put("SentryEvents", events[-MAX_EVENTS:])
        params.put("SentryUnseen", (params.get("SentryUnseen") or 0) + 1)
        params.put("SentryRecordingUntil", 0.)
        clip_t = None

    rk.keep_time()


if __name__ == "__main__":
  main()
