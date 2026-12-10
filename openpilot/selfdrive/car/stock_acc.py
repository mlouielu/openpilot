from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import DBC as MAZDA_DBC
from opendbc.car.structs import car

MAZDA_PT_BUS = 0
# CRZ_INFO.ACCEL_CMD is 1/1024 m/s^2 per bit, -4 to 4 m/s^2. Fit against aEgo while stock ACC drove: r 0.89, 0.25 s ahead
MAZDA_ACCEL_CMD_SCALE = 1 / 1024


class StockAcc:
  """What the car's own ACC is asking for, for cars where openpilot doesn't control speed"""
  def __init__(self, CP: car.CarParams):
    self.cp = None
    if CP.brand == "mazda" and not CP.openpilotLongitudinalControl:
      self.cp = CANParser(MAZDA_DBC[CP.carFingerprint][Bus.pt], [("CRZ_INFO", float('nan')), ("CRZ_CTRL", float('nan'))], MAZDA_PT_BUS)
    self.accel_cmd = 0.0
    self.lead_detected = False
    self.lead_distance_bars = 0

  @property
  def available(self) -> bool:
    return self.cp is not None

  def update(self, can_list: list[tuple[int, list[CanData]]]) -> None:
    if self.cp is None:
      return
    self.cp.update(can_list)
    self.accel_cmd = self.cp.vl["CRZ_INFO"]["ACCEL_CMD"] * MAZDA_ACCEL_CMD_SCALE
    # the cluster's car icon, as in the 2022 fork. Unverified, the DBC also names this bit ACC_GAS_MAYBE
    self.lead_detected = self.cp.vl["CRZ_CTRL"]["RADAR_HAS_LEAD"] == 1
    # 0 no lead, 1 farthest to 5 nearest. Unverified
    self.lead_distance_bars = int(self.cp.vl["CRZ_CTRL"]["RADAR_LEAD_RELATIVE_DISTANCE"])
