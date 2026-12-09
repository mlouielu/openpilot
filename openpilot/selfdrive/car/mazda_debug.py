"""Mazda CAN fields under investigation, decoded for the debug overlay. Nothing here is used for control."""
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import car

PT_BUS = 0
GEAR = 552         # GEAR.GEAR_BOX 36|4: 1-6 in D, 0 P, 14 R, 15 shifting. Matched rpm/km/h to the 6AT's ratios
ENGINE_DATA = 514  # RPM 7|16 x0.25
FUEL_LEFT = 0x4f6  # byte2 x 0.25 L, matched the gauge and the trip computer's mpg
COUNTERS = 0x420  # 8 bit counters: byte2 fuel used ~0.2 mL each (1.5/s at idle, ~0 in fuel cut), byte1 distance ~0.2 m each
TRIP_AVG = 0x4f3  # bytes 4-5: trip A's average, 0.01 L/100km, updated once a minute, 0xfffe after a reset
RANGE = 0x3d1      # intel 50|9: distance to empty in miles, 1 step per mile driven (bits 0-1 of byte6 are something else)
TANK_RAW = 0x43d   # bytes 2-3 fall and slosh like a raw tank sender
RADAR_TRACKS = range(0x361, 0x365)  # like zoompilot: DIST_OBJ 7|12 x0.0625 m, ANG_OBJ 11|12 x0.015625 deg, RELV_OBJ 31|11 x0.0625 m/s
RADAR_EMPTY = (4095, 2046, -16)
LOAD_FD = 0xfd    # intel 41|14: engine load, sits at a floor while coasting in fuel cut. Fuel is ~ rpm x load
LOAD_167 = 0x167  # motorola 38|6: a coarser engine load
ADDRS = {GEAR, ENGINE_DATA, FUEL_LEFT, COUNTERS, TRIP_AVG, RANGE, TANK_RAW, LOAD_FD, LOAD_167, *RADAR_TRACKS}


def _signed(v: int, bits: int) -> int:
  return v - (1 << bits) if v & (1 << (bits - 1)) else v


def decode_radar_track(dat: bytes) -> tuple[float, float, float] | None:
  """dist m, angle deg, relative speed m/s, or None for an empty slot"""
  raw = ((dat[0] << 4) | (dat[1] >> 4), _signed(((dat[1] & 0xF) << 8) | dat[2], 12), _signed((dat[3] << 3) | (dat[4] >> 5), 11))
  if raw == RADAR_EMPTY:
    return None
  return raw[0] * 0.0625, raw[1] * 0.015625, raw[2] * 0.0625


class MazdaDebug:
  def __init__(self, CP: car.CarParams):
    self.enabled = CP.brand == "mazda"
    self.frames: dict[int, bytes] = {}

  def update(self, can_list: list[tuple[int, list[CanData]]]) -> None:
    if not self.enabled:
      return
    for _, frames in can_list:
      for address, dat, src in frames:
        if src == PT_BUS and address in ADDRS and len(dat) >= 8:
          self.frames[address] = bytes(dat)

  @property
  def gear(self) -> int:
    d = self.frames.get(GEAR)
    return (d[4] >> 1) & 0xF if d else -1

  @property
  def rpm(self) -> float:
    d = self.frames.get(ENGINE_DATA)
    return ((d[0] << 8) | d[1]) * 0.25 if d else 0.

  @property
  def fuel_left_l(self) -> float:
    d = self.frames.get(FUEL_LEFT)
    return d[2] * 0.25 if d else -1.

  @property
  def fuel_counter(self) -> int:
    d = self.frames.get(COUNTERS)
    return d[2] if d else -1

  @property
  def distance_counter(self) -> int:
    d = self.frames.get(COUNTERS)
    return d[1] if d else -1

  @property
  def trip_avg_raw(self) -> int:
    d = self.frames.get(TRIP_AVG)
    return (d[4] << 8) | d[5] if d else -1

  @property
  def range_raw(self) -> bytes:
    return self.frames.get(RANGE, b"")

  @property
  def range_mi(self) -> int:
    d = self.frames.get(RANGE)
    return (int.from_bytes(d, "little") >> 50) & 0x1FF if d else -1

  @property
  def tank_raw(self) -> int:
    d = self.frames.get(TANK_RAW)
    return (d[2] << 8) | d[3] if d else -1

  @property
  def load_fd(self) -> int:
    d = self.frames.get(LOAD_FD)
    return (int.from_bytes(d, "little") >> 41) & 0x3FFF if d else -1

  @property
  def load_167(self) -> int:
    d = self.frames.get(LOAD_167)
    return (d[4] >> 1) & 0x3F if d else -1

  @property
  def radar_tracks(self) -> list[tuple[int, float, float, float]]:
    tracks = []
    for slot, addr in enumerate(RADAR_TRACKS):
      d = self.frames.get(addr)
      track = decode_radar_track(d) if d else None
      if track is not None:
        tracks.append((slot, *track))
    return tracks

  def fill(self, msg) -> None:
    msg.gear = self.gear
    msg.rpm = self.rpm
    msg.fuelLeftL = self.fuel_left_l
    msg.fuelCounter = self.fuel_counter
    msg.distanceCounter = self.distance_counter
    msg.tripAvgRaw = self.trip_avg_raw
    msg.rangeRaw = self.range_raw
    msg.rangeMi = self.range_mi
    msg.tankRaw = self.tank_raw
    msg.loadFd = self.load_fd
    msg.load167 = self.load_167
    radar_tracks = self.radar_tracks
    tracks = msg.init('radarTracks', len(radar_tracks))
    for t, (slot, dist, angle, v_rel) in zip(tracks, radar_tracks, strict=True):
      t.slot, t.dist, t.angle, t.vRel = slot, dist, angle, v_rel
