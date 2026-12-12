from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.stock_acc import StockAcc, MAZDA_PT_BUS


def crz_info(packer: CANPacker, accel_cmd: float, t: int) -> list[tuple[int, list[CanData]]]:
  addr, dat, bus = packer.make_can_msg("CRZ_INFO", MAZDA_PT_BUS, {"ACCEL_CMD": accel_cmd})
  return [(t, [CanData(addr, dat, bus)])]


def crz_ctrl(has_lead: bool, distance: int, t: int) -> list[tuple[int, list[CanData]]]:
  # bit 23 and the top 3 bits of byte 3, the rest left clear
  return [(t, [CanData(0x21C, bytes([0, 0, 0x80 * has_lead, distance << 5, 0, 0, 0, 0]), MAZDA_PT_BUS)])]


class TestStockAcc(OpenpilotTestCase):
  def test_mazda_accel_cmd(self):
    stock_acc = StockAcc(car.CarParams(brand="mazda", carFingerprint="MAZDA_CX5_2022"))
    assert stock_acc.available
    packer = CANPacker("mazda_2017")
    # m/s^2 in 1/1024 steps from -4
    for i, (accel_cmd, expected) in enumerate([(0., 0.0), (1., 1.0), (-1269 / 1024, -1269 / 1024), (4095 / 1024, 4095 / 1024), (-4., -4.0)]):
      stock_acc.update(crz_info(packer, accel_cmd, i * 20_000_000))
      assert abs(stock_acc.accel_cmd - expected) < 1e-6, (accel_cmd, stock_acc.accel_cmd)

  def test_mazda_lead(self):
    stock_acc = StockAcc(car.CarParams(brand="mazda", carFingerprint="MAZDA_CX5_2022"))
    assert not stock_acc.lead_detected and stock_acc.lead_distance_bars == 0
    for i, (has_lead, distance) in enumerate([(True, 5), (True, 1), (False, 0), (True, 3)]):
      stock_acc.update(crz_ctrl(has_lead, distance, i * 20_000_000))
      assert stock_acc.lead_detected == has_lead and stock_acc.lead_distance_bars == distance

  def test_unavailable(self):
    for CP in (car.CarParams(brand="toyota"), car.CarParams(brand="mazda", carFingerprint="MAZDA_CX5_2022", openpilotLongitudinalControl=True)):
      stock_acc = StockAcc(CP)
      assert not stock_acc.available
      stock_acc.update(crz_info(CANPacker("mazda_2017"), 1024, 0))
      stock_acc.update(crz_ctrl(True, 5, 0))
      assert stock_acc.accel_cmd == 0.0 and not stock_acc.lead_detected
