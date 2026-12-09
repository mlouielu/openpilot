"""Mazda fuel flow and mpg from the 0x420 counters in mazdaDebug, shared by the debug overlay and the eco dial."""
from collections import deque

L_PER_GAL = 3.785
MS_TO_MPH = 2.237
MPG_CAP = 80  # like the cluster's gauge
# 0x420's counters, fit to trip A's own average in 0x4f3 (updated once a minute). On three drives the fuel/distance ratio
# was 0.9939, 0.995 and 0.9968 mL per m and reproduced the cluster's average to 0.03 mpg, so the cluster uses these same
# counters: byte1 distance 0.2 m, byte2 fuel 0.1991 mL per count. Not both exactly 0.2, the ratio sits 0.5% under 1
ML_PER_COUNT = 0.1991
M_PER_DIST_COUNT = 0.2
# faster than this is a counter jump (replay seek, glitch), not fuel or distance
MAX_FUEL_COUNTS_PER_S = 60e3 / 3600 / ML_PER_COUNT  # 60 L/h
MAX_DIST_COUNTS_PER_S = 70 / M_PER_DIST_COUNT  # 70 m/s


def instant_mpg(v_ego: float, lph: float) -> float | None:
  """mph / gal/h, capped like the cluster. None when stopped: burning fuel without moving has no mpg"""
  if v_ego <= 1:
    return None
  gph = lph / L_PER_GAL
  return min(v_ego * MS_TO_MPH / gph, MPG_CAP) if gph > 1e-3 else MPG_CAP


def trip_a_mpg(raw: int) -> float | None:
  """the car's trip A average from mazdaDebug.tripAvgRaw (0.01 L/100km), None right after a reset or if unknown"""
  return 235.215 / (raw * 0.01) if 0 < raw < 0x8000 else None


class FuelTracker:
  """Fuel flow over a sliding window, and this drive's fuel and distance, from the wrapping 8 bit counters"""
  def __init__(self, window: float):
    self.window = window
    self._steps: deque[tuple[float, int]] = deque()
    self._last: tuple[float, int, int] | None = None
    self.trip_counts = 0
    self.trip_m = 0.

  def reset(self) -> None:
    self._steps.clear()
    self._last = None
    self.trip_counts, self.trip_m = 0, 0.

  def update(self, now: float, fuel_counter: int, distance_counter: int) -> None:
    """call once per new mazdaDebug message"""
    if fuel_counter < 0:
      return
    if self._last is not None:
      dt = min(now - self._last[0], 1.)
      steps = (fuel_counter - self._last[1]) % 256
      if steps <= MAX_FUEL_COUNTS_PER_S * dt + 2:
        self.trip_counts += steps
        self._steps.append((now, steps))
      # the car's own distance counter, like the cluster's trip A
      dist_steps = (distance_counter - self._last[2]) % 256
      if dist_steps <= MAX_DIST_COUNTS_PER_S * dt + 2:
        self.trip_m += dist_steps * M_PER_DIST_COUNT
    self._last = (now, fuel_counter, distance_counter)

  def rate(self, now: float) -> float:
    """fuel counter steps per second over the window"""
    while self._steps and now - self._steps[0][0] > self.window:
      self._steps.popleft()
    return sum(s for _, s in self._steps) / self.window if self._steps else 0.

  def lph(self, now: float) -> float:
    return self.rate(now) * ML_PER_COUNT * 3600 / 1e3

  @property
  def trip_l(self) -> float:
    return self.trip_counts * ML_PER_COUNT / 1e3

  @property
  def trip_mpg(self) -> float:
    return (self.trip_m / 1609.344) / (self.trip_l / L_PER_GAL) if self.trip_l > 0.01 else 0.
