from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.mazda_debug import MazdaDebug, FUEL_LEFT, COUNTERS, TANK_RAW, PT_BUS, decode_radar_track


def can(*frames: tuple[int, bytes], src: int = PT_BUS) -> list[tuple[int, list[CanData]]]:
  return [(0, [CanData(addr, dat, src) for addr, dat in frames])]


def radar_frame(dist_raw: int, ang_raw: int, relv_raw: int) -> bytes:
  d, a, r = dist_raw & 0xFFF, ang_raw & 0xFFF, relv_raw & 0x7FF
  return bytes([d >> 4, ((d & 0xF) << 4) | (a >> 8), a & 0xFF, r >> 3, (r & 7) << 5, 0, 0, 0])


class TestMazdaDebug(OpenpilotTestCase):
  def setUp(self):
    self.dbg = MazdaDebug(car.CarParams(brand="mazda"))
    self.packer = CANPacker("mazda_2017")

  def test_gear_and_rpm_match_the_dbc(self):
    for gear in (0, 1, 4, 6, 14, 15):
      addr, dat, _ = self.packer.make_can_msg("GEAR", PT_BUS, {"GEAR_BOX": gear})
      self.dbg.update(can((addr, dat)))
      assert self.dbg.gear == gear
    addr, dat, _ = self.packer.make_can_msg("ENGINE_DATA", PT_BUS, {"RPM": 2150})
    self.dbg.update(can((addr, dat)))
    assert self.dbg.rpm == 2150

  def test_fuel(self):
    self.dbg.update(can((FUEL_LEFT, bytes([0, 0, 44, 0, 0, 0, 0, 0])),
                        (COUNTERS, bytes([0x75, 0x21, 0x35, 0x32, 0, 0x01, 0xf6, 0x36])),  # a real frame
                        (TANK_RAW, bytes([0, 0, 0x22, 0x27, 0, 0, 0, 0]))))
    assert self.dbg.fuel_left_l == 11.0
    assert (self.dbg.fuel_counter, self.dbg.distance_counter) == (0x35, 0x21)
    assert self.dbg.tank_raw == 0x2227

  def test_range(self):
    # 0x3d1 at the start and end of a 13.8 mi drive
    for frame, miles in ((bytes([0, 0, 0, 0, 0, 0x3b, 0x5e, 0x19]), 87), (bytes([0, 0, 0, 0, 0, 0x3b, 0x26, 0x19]), 73)):
      self.dbg.update(can((0x3d1, frame)))
      assert self.dbg.range_mi == miles

  def test_trip_avg(self):
    self.dbg.update(can((0x4f3, bytes([0x24, 0x50, 0, 0, 0x03, 0xd1, 0x01, 0x60]))))  # 24.1 mpg in a drive
    assert self.dbg.trip_avg_raw == 977

  def test_engine_load(self):
    fd = (11230 << 41).to_bytes(8, "little")  # intel 41|14
    l167 = bytes([0, 0, 0, 0, 39 << 1, 0, 0, 0])  # motorola 38|6
    self.dbg.update(can((0xfd, fd), (0x167, l167)))
    assert (self.dbg.load_fd, self.dbg.load_167) == (11230, 39)

  def test_radar_tracks(self):
    assert decode_radar_track(radar_frame(4095, 2046, -16)) is None
    assert decode_radar_track(radar_frame(512, -64, -32)) == (32.0, -1.0, -2.0)
    self.dbg.update(can((0x361, radar_frame(512, -64, -32)), (0x362, radar_frame(4095, 2046, -16))))
    assert self.dbg.radar_tracks == [(0, 32.0, -1.0, -2.0)]

  def test_unknown_until_seen(self):
    assert (self.dbg.gear, self.dbg.fuel_left_l, self.dbg.fuel_counter, self.dbg.tank_raw, self.dbg.load_fd, self.dbg.load_167,
            self.dbg.distance_counter, self.dbg.trip_avg_raw, self.dbg.range_mi) == (-1, -1., -1, -1, -1, -1, -1, -1, -1)

  def test_only_mazda_bus_0(self):
    self.dbg.update(can((FUEL_LEFT, bytes([0, 0, 44, 0, 0, 0, 0, 0])), src=2))
    assert self.dbg.fuel_left_l == -1.
    other = MazdaDebug(car.CarParams(brand="toyota"))
    other.update(can((FUEL_LEFT, bytes([0, 0, 44, 0, 0, 0, 0, 0]))))
    assert other.fuel_left_l == -1.
