from opendbc.car.structs import car
from opendbc.car.can_definitions import CanData

# Mazda, decoded from raw bytes since the upstream DBC doesn't name these yet
MAZDA_PT_BUS = 0
MAZDA_TRIP_ECONOMY = 1267  # 0x4f3, MSG_10
MAZDA_COUNTERS = 1056  # 0x420, CHECK_AND_TEMP
L100KM_TO_MPG = 235.215
METERS_PER_COUNT = 0.2  # distance counter
ML_PER_COUNT = 0.199  # fuel used counter
MIN_DRIVE_M = 160.  # 0.1 mi before the drive's average means anything


class MazdaFuel:
  """The cluster's fuel economy, for the UI"""
  def __init__(self, CP: car.CarParams):
    self.enabled = CP.brand == "mazda"
    self.trip_avg_mpg = 0.
    self.drive_m = self.drive_ml = 0.
    self._counters: tuple[int, int] | None = None

  def update(self, can_list: list[tuple[int, list[CanData]]]) -> None:
    if not self.enabled:
      return

    for _, frames in can_list:
      for address, dat, src in frames:
        if src == MAZDA_PT_BUS and address == MAZDA_TRIP_ECONOMY and len(dat) > 5:
          # trip A's average in 0.01 L/100km, recomputed once a minute; 0xfffe right after a reset, before the first one
          raw = (dat[4] << 8) | dat[5]
          self.trip_avg_mpg = L100KM_TO_MPG / (raw * 0.01) if 0 < raw < 0x8000 else 0.
        elif src == MAZDA_PT_BUS and address == MAZDA_COUNTERS and len(dat) > 2:
          # both count up and wrap from 255 to 0
          counters = (dat[1], dat[2])
          if self._counters is not None:
            self.drive_m += ((counters[0] - self._counters[0]) % 256) * METERS_PER_COUNT
            self.drive_ml += ((counters[1] - self._counters[1]) % 256) * ML_PER_COUNT
          self._counters = counters

  @property
  def drive_avg_mpg(self) -> float:
    if self.drive_m < MIN_DRIVE_M or self.drive_ml <= 0.:
      return 0.
    return L100KM_TO_MPG / ((self.drive_ml / 1e3) / (self.drive_m / 1e5))  # L per 100 km
