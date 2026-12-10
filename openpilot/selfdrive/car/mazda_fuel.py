from opendbc.car.structs import car
from opendbc.car.can_definitions import CanData

# Mazda, decoded from raw bytes since the upstream DBC doesn't name these yet
MAZDA_PT_BUS = 0
MAZDA_TRIP_ECONOMY = 1267  # 0x4f3, MSG_10
L100KM_TO_MPG = 235.215


class MazdaFuel:
  """The cluster's fuel economy, for the UI"""
  def __init__(self, CP: car.CarParams):
    self.enabled = CP.brand == "mazda"
    self.trip_avg_mpg = 0.

  def update(self, can_list: list[tuple[int, list[CanData]]]) -> None:
    if not self.enabled:
      return

    for _, frames in can_list:
      for address, dat, src in frames:
        if src == MAZDA_PT_BUS and address == MAZDA_TRIP_ECONOMY and len(dat) > 5:
          # trip A's average in 0.01 L/100km, recomputed once a minute; 0xfffe right after a reset, before the first one
          raw = (dat[4] << 8) | dat[5]
          self.trip_avg_mpg = L100KM_TO_MPG / (raw * 0.01) if 0 < raw < 0x8000 else 0.
