from opendbc.car.structs import car
from opendbc.car.can_definitions import CanData

# Mazda, decoded from raw bytes since the upstream DBC doesn't cover these fully
MAZDA_PT_BUS = 0
MAZDA_BRAKE = 120  # BRAKE
MAZDA_TRACTION = 1045  # TRACTION


class BrakeLights:
  """Whether the brake lights are on, including when the car brakes by itself (e.g. stock ACC).
  Brands without a known signal fall back to the brake pedal."""
  def __init__(self, CP: car.CarParams):
    self.mazda = CP.brand == "mazda"
    self.car_braking = False
    self.pressure = 0.0

  def update(self, can_list: list[tuple[int, list[CanData]]]) -> None:
    if not self.mazda:
      return

    for _, frames in can_list:
      for address, dat, src in frames:
        if src != MAZDA_PT_BUS:
          continue
        if address == MAZDA_TRACTION and len(dat) > 6:
          # TRACTION.BRAKE (bit 55), also on for stock ACC braking
          self.car_braking = bool(dat[6] >> 7)
        elif address == MAZDA_BRAKE and len(dat) > 4:
          # 10 bit pressure over bytes 3 and 4, upstream BRAKE_PRESSURE (39|8) only has the low 8 bits
          self.pressure = float((((dat[3] & 0x3) << 8) | dat[4]) - 152)

  def on(self, CS: car.CarState) -> bool:
    return CS.brakePressed or self.car_braking
