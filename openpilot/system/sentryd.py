#!/usr/bin/env python3
"""Sentry mode: record a short clip when someone moves the parked car.

Once the engine has been off for ARM_DELAY_S, the accelerometer is checked at 10 Hz. Sustained motion sets
SentryRecording for CLIP_S, which keeps camerad, encoderd, loggerd and micd running like police recording does.
The cameras are off until then, so a clip starts a second or two after the motion did.

Motion detection is ported from StarPilot's sentry_mode/policy.py (MIT): a change in the acceleration magnitude
above SENSITIVITY between samples is one trigger, and WARNING_COUNT triggers within WINDOW_S is an event.
"""
import datetime
import math
import time
from collections import deque

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper

DT = 0.1
ARM_DELAY_S = 90.
MAX_SAMPLE_AGE_S = 0.5
SENSITIVITY = 0.04  # m/s^2
WARNING_COUNT = 10
WINDOW_S = 60.
CLIP_S = 30.
BOOKMARK_AFTER_S = 5.  # loggerd is up by then
COOLDOWN_S = 10.  # the device settles after the cameras and fan stop
MAX_CLIPS_PER_HOUR = 10
MAX_EVENTS = 100


class MotionDetector:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self._prev_magnitude: float | None = None
    self._triggers: deque[float] = deque()

  def update(self, t: float, accel: tuple[float, float, float]) -> bool:
    """True when the motion adds up to an event"""
    magnitude = math.hypot(*accel)
    prev, self._prev_magnitude = self._prev_magnitude, magnitude
    if prev is None or abs(magnitude - prev) <= SENSITIVITY:
      return False

    self._triggers.append(t)
    while self._triggers and t - self._triggers[0] > WINDOW_S:
      self._triggers.popleft()
    if len(self._triggers) >= WARNING_COUNT:
      self._triggers.clear()
      return True
    return False


class Sentry:
  def __init__(self):
    self.motion = MotionDetector()
    self.armed_since: float | None = None
    self.recording_until: float | None = None
    self.quiet_until = 0.
    self.clip_starts: deque[float] = deque()

  @property
  def recording(self) -> bool:
    return self.recording_until is not None

  def update(self, t: float, parked: bool, accel: tuple[float, float, float] | None) -> bool:
    """parked: enabled, engine off, offroad and not police recording. accel: None when stale. True when a clip starts"""
    if self.recording_until is not None and t >= self.recording_until:
      self.recording_until = None
      self.quiet_until = t + COOLDOWN_S

    if not parked or accel is None:
      self.armed_since = None
      self.motion.reset()
      return False
    if self.armed_since is None:
      self.armed_since = t
    if t - self.armed_since < ARM_DELAY_S or self.recording or t < self.quiet_until:
      self.motion.reset()
      return False

    if not self.motion.update(t, accel):
      return False
    while self.clip_starts and t - self.clip_starts[0] > 3600.:
      self.clip_starts.popleft()
    if len(self.clip_starts) >= MAX_CLIPS_PER_HOUR:
      return False
    self.clip_starts.append(t)
    self.recording_until = t + CLIP_S
    return True


def main():
  params = Params()
  pm = messaging.PubMaster(['userBookmark'])
  sm = messaging.SubMaster(['accelerometer', 'deviceState', 'pandaStates'])
  rk = Ratekeeper(1. / DT, print_delay_threshold=None)
  sentry = Sentry()
  accel_t = 0.
  clip_t: float | None = None
  clip_time = 0
  bookmarked = False

  while True:
    sm.update(0)
    t = time.monotonic()

    ignition = any(ps.ignitionLine or ps.ignitionCan for ps in sm['pandaStates'])
    parked = params.get_bool("SentryMode") and not ignition and not sm['deviceState'].started and \
             not params.get_bool("PoliceRecording")
    if sm.updated['accelerometer']:
      accel_t = t
    v = sm['accelerometer'].acceleration.v
    accel = (v[0], v[1], v[2]) if t - accel_t < MAX_SAMPLE_AGE_S and len(v) == 3 else None

    if sentry.update(t, parked, accel):
      params.put_bool("SentryRecording", True)
      # wall time, for the event list
      clip_t, clip_time, bookmarked = t, int(datetime.datetime.now().timestamp()), False

    if clip_t is not None:
      if not bookmarked and t - clip_t > BOOKMARK_AFTER_S:
        # keeps the deleter off the clip
        pm.send('userBookmark', messaging.new_message('userBookmark'))
        bookmarked = True
      if not sentry.recording:
        events = params.get("SentryEvents") or []
        events.append({"time": clip_time, "route": params.get("CurrentRoute") or ""})
        params.put("SentryEvents", events[-MAX_EVENTS:])
        params.put("SentryUnseen", (params.get("SentryUnseen") or 0) + 1)
        params.put_bool("SentryRecording", False)
        clip_t = None

    rk.keep_time()


if __name__ == "__main__":
  main()
