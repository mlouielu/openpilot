from opendbc.car.structs import car
from opendbc.car.can_definitions import CanData

# Mazda, decoded from raw bytes: the upstream DBC has EPB.EPB_ACTIVE (29|1) but carstate doesn't read it
MAZDA_PT_BUS = 0
MAZDA_EPB = 121  # EPB


class ParkingBrake:
  """Fills carState.parkingBrake where the car port leaves it out, so openpilot's parking brake alert works"""
  def __init__(self, CP: car.CarParams):
    self.mazda = CP.brand == "mazda"
    self.engaged = False

  def update(self, can_list: list[tuple[int, list[CanData]]]) -> None:
    if not self.mazda:
      return

    for _, frames in can_list:
      for address, dat, src in frames:
        if src == MAZDA_PT_BUS and address == MAZDA_EPB and len(dat) > 3:
          # EPB_ACTIVE: set at the start of a drive, cleared once before moving, set again after parking
          self.engaged = bool((dat[3] >> 5) & 1)

  def apply(self, CS: car.CarState) -> None:
    if self.mazda:
      CS.parkingBrake = self.engaged
