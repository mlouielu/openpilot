import itertools
import time

from opendbc.car.can_definitions import CanData
from opendbc.car.structs import car

# Mazda, decoded from raw bytes like mazda_fuel
MAZDA_PT_BUS = 0
MAZDA_CRZ_BTNS = 157  # 0x9d
MAZDA_CRZ_INFO = 539  # 0x21b
MAZDA_CRZ_CTRL = 540  # 0x21c
TAKEOVER_HOLD_S = 2.0
POLICE_HOLD_S = 1.5  # policerecd's long press of distance-, which must not also take a bar away
PENDING_TIMEOUT_S = 60.  # asked to take over: wait this long for stock cruise to be cancelled
# RES while openpilot drives is the driver's hint to slow down: a glide, or pressed again this soon a stop. Pressed
# again later it calls the glide off (drive 31: 40 presses during glides at highway speed and no way out of one but
# the gas; a restart, drive 30's wish for more of it, is a press after that), as it does a stop; the gas and
# disengaging call a hint off too. A glide lasts SLOW_HINT_GLIDE_S, a stop until the car is nearly stopped. Under
# SLOW_HINT_MIN_SPEED RES is left to resume from a stop
SLOW_HINT_DOUBLE_S = 1.0
SLOW_HINT_GLIDE_S = 10.
SLOW_HINT_MIN_SPEED = 1.  # m/s
SLOW_HINT_STOPPED = 0.3  # m/s, the hold has it
# Developer only, while a race test (MazdaRaceTest) runs: a short press of distance+ is a test stop, the stop of a stop
# sign without one. The stop hint's braking to a standstill, the stop held there for TEST_STOP_HOLD_S, and then a test
# launch: the planner replays a launch the model made in place of the model's request (accel_boost.py SlowHint). The
# model's own never came: standing on an open road it has nothing to go for (route 9c, five holds run out: its stop
# flag stayed and it asked -0.09 to -0.13 until the driver's gas 0.9 to 16 s later; rolling from that at 0.2 to 0.4 m/s
# it dropped the flag, and at 0.4 to 1.8 m/s, the gas let go, it asked -0.14 to +0.31). The test launch is over, and
# the model has the car back, at TEST_LAUNCH_END_SPEED or after TEST_LAUNCH_S. Pressed again, RES, the gas and
# disengaging call the stop or the launch off.
# HEURISTIC: TEST_STOP_HOLD_S is a test's choice, long enough for what the test is of: the body latched its hold 3.9 to
# 5.2 s after the standstill at the silenced stops of routes 98 to 9b, and the launch should come some seconds after.
# HEURISTICS: TEST_LAUNCH_END_SPEED is twice the speed the final stop works under (accel_boost.py FINAL_STOP_SPEED),
# where a model still asking to slow would have the car braked to a stop again, as it asked on route 9c up to
# 1.8 m/s. TEST_LAUNCH_S is for a launch that doesn't get there: the replay's 0.5 s before the go, the
# 2.1 s the car took at most to roll after it at the launches replayed, the 4 s to the speed at the replay's cap, and
# half as much again
TEST_STOP_HOLD_S = 8.
TEST_LAUNCH_END_SPEED = 2.  # m/s
TEST_LAUNCH_S = 10.
# In race tests 7 and 8 (own cruise, rejoin) every launch from a standstill is a creep, the test launch's and any
# other: the stretch those modes are about is from the launch until the restarted radar has joined the cruise again,
# and mode 8's rejoin, the cruise let go for a moment, is to happen slow. The planner holds the car at a creep
# (accel_boost.py TEST_CREEP_SPEED) from the car's first roll until a frame of the radar's is engaged or RACE_TEST_CREEP_S
# of the mode has passed. RES, distance+, the gas and disengaging call it off.
# HEURISTICS: mode 7 never asks the radar in, so its 20 s is the longest the radar withheld ACC_SET_ALLOWED after a
# return, 17.95 s of 13 returns, and 2 s. Mode 8's 30 s is the radar's return above 1.75 m/s, some 5 s after the roll
# at the creep's 0.3 m/s^2, the 15 s it is given to start up (opendbc radar_race.py RADAR_UP_FRAMES), and 10 s for
# the rejoin's conditions
RADAR_SEEN_S = 0.2  # a radar frame no older counts as the radar talking
# a takeover may also happen while moving, below this speed: the radar's AEB goes off with it
MOVING_TAKEOVER_MAX_KPH = 130.
# handed back, the radar restarts and takes no SET for ~12 s: wait for its ACC_SET_ALLOWED, at most this long
RADAR_BOOT_TIMEOUT_S = 60.

# following time per distance bar, the stock radar's: its gaps when following, ~50/40/30/25 m at 80 km/h
FOLLOW_TIMES_S = {4: 2.2, 3: 1.8, 2: 1.4, 1: 1.1}
DEFAULT_BARS = 4
STOP_DISTANCE_M = 4.0  # behind a stopped lead, like the stock radar's 2-4 m


def follow_time(bars: int) -> float:
  return FOLLOW_TIMES_S.get(bars, FOLLOW_TIMES_S[DEFAULT_BARS])


# the cluster's lead distance, 1 (farther than four bars), 2 to 4 (at four to two bars), 5 (at one bar or nearer).
# The levels meet halfway between the bars' following times
_TIMES = [FOLLOW_TIMES_S[b] for b in (4, 3, 2, 1)]
LEAD_LEVEL_EDGES_S = (_TIMES[0] + (_TIMES[0] - _TIMES[1]) / 2, *((a + b) / 2 for a, b in itertools.pairwise(_TIMES)))
LEAD_LEVEL_HYST_S = 0.05


def lead_distance_level(level: int, gap_s: float) -> int:
  """The cluster's level for a time gap to the lead. The level shown (0 for none) is kept until the gap leaves its
  band by LEAD_LEVEL_HYST_S, so it doesn't flicker between two levels"""
  new = 1 + sum(gap_s < edge for edge in LEAD_LEVEL_EDGES_S)
  if 1 <= level <= 5 and new != level:
    upper = LEAD_LEVEL_EDGES_S[level - 2] if level > 1 else float('inf')
    lower = LEAD_LEVEL_EDGES_S[level - 1] if level < 5 else 0.
    if lower - LEAD_LEVEL_HYST_S <= gap_s < upper + LEAD_LEVEL_HYST_S:
      return level
  return new


class MazdaLong:
  """openpilot longitudinal on the Mazda. Holding distance+ switches between the stock radar and openpilot, ending
  whichever cruise is engaged; disengaging only disengages. The distance buttons step the stock 4 bars of following time,
  and RES while openpilot drives hints at a glide or a stop. While a race test runs a short press of distance+ is a
  test stop instead"""
  def __init__(self, CP: car.CarParams, bars: int = DEFAULT_BARS):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self.bars = bars if bars in FOLLOW_TIMES_S else DEFAULT_BARS
    self.want_openpilot = False
    self._requested_ns = 0
    self._pressed: dict[str, int | None] = {"less": None, "more": None}  # when each button went down
    self._hold_done = False
    self._lead_level = 0
    self.radar_booting = False  # handed back, until the radar first takes SET again
    self._boot_ns = 0
    self._radar_owned_prev = False
    self.slow_hint = "none"  # as custom.StockAcc.SlowHint
    self.hint_left = 0.  # s of the glide left, or of the test stop's hold, for the screen
    self._hint_ns = 0
    self._stopped_ns: int | None = None  # since when a test stop has stood
    self._launch_ns = 0  # when its test launch began
    self._radar_engaged_ns: int | None = None  # when the radar's last frame came, if its cruise was engaged in it
    self._stood = False  # a creep modes' standstill, the next roll is a creep
    self._creep_ns: int | None = None  # since when the creep runs
    self._res_down = False

  def lead_level(self, gap_s: float | None) -> int | None:
    """The cluster's lead distance for the time gap to the lead, None when there is no gap to go by"""
    self._lead_level = 0 if gap_s is None else lead_distance_level(self._lead_level, gap_s)
    return self._lead_level or None

  def update(self, can_list: list[tuple[int, list[CanData]]], cc_enabled: bool, radar_owned: bool, v_ego: float = 0.,
             gas: bool = False, stock_op: bool = False, test_stop: bool = False, creep_s: float = 0.) -> None:
    """stock_op: stock+OP is switched on, so openpilot also sets the acceleration while the radar has the bus.
    test_stop: a race test runs, so a short press of distance+ is a test stop. creep_s: every launch is a creep, for
    at most this long (RACE_TEST_CREEP_S), 0 for none"""
    if not self.enabled or not can_list:
      return
    # openpilot drives: it owns the radar, or its acceleration goes out behind the live radar's frames. A RES press
    # while the stock MRCC is engaged changes nothing on the car (drives 5f, 60: the set speed stayed), so it is free
    # to be the hint there too
    driving = cc_enabled and (radar_owned or stock_op)

    for nanos, frames in can_list:
      for address, dat, src in frames:
        if src != MAZDA_PT_BUS or len(dat) < 3:
          continue
        if address == MAZDA_CRZ_BTNS:
          # each button with its inverted copy
          self._button("less", bool(dat[0] & 0x80) and not dat[1] & 0x01, nanos, radar_owned)
          self._button("more", bool(dat[0] & 0x40) and not dat[2] & 0x80, nanos, radar_owned, test_stop and driving)
          res = bool(dat[0] & 0x04) and not dat[2] & 0x08
          if res and not self._res_down:
            self._hint_pressed(nanos, driving, v_ego)
          self._res_down = res
        elif address == MAZDA_CRZ_INFO and len(dat) > 4:
          if dat[4] & 0x04:
            self.radar_booting = False  # ACC_SET_ALLOWED: ready
          self._radar_engaged_ns = nanos if dat[0] == 0x01 and dat[4] & 0x02 else None  # plain cruise, ACC_ACTIVE
        elif address == MAZDA_CRZ_CTRL and not radar_owned:
          # follow the stock setting while the radar has the bus, 1 is 4 bars ... 4 is 1 bar, 0 cruise unavailable
          setting = (dat[2] >> 2) & 0x7
          if 1 <= setting <= 4:
            self.bars = 5 - setting

    if self._radar_owned_prev and not radar_owned:
      self.radar_booting, self._boot_ns = True, can_list[-1][0]
    self._radar_owned_prev = radar_owned
    if self.radar_booting and (self.want_openpilot or can_list[-1][0] - self._boot_ns > RADAR_BOOT_TIMEOUT_S * 1e9):
      self.radar_booting = False

    if self.want_openpilot and not radar_owned and can_list[-1][0] - self._requested_ns > PENDING_TIMEOUT_S * 1e9:
      self.want_openpilot = False  # stock cruise never ended

    if not driving or gas or (self.slow_hint == "stop" and v_ego < SLOW_HINT_STOPPED) or \
       (self.slow_hint == "glide" and can_list[-1][0] - self._hint_ns > SLOW_HINT_GLIDE_S * 1e9):
      self.slow_hint = "none"

    # a test stop stands for TEST_STOP_HOLD_S, then its test launch runs until the car is under way
    now = can_list[-1][0]
    if self.slow_hint in ("testStop", "testLaunch") and not test_stop:
      self.slow_hint = "none"  # the race test switched off
    if self.slow_hint != "testStop" or v_ego >= SLOW_HINT_STOPPED:
      self._stopped_ns = None
    elif self._stopped_ns is None:
      self._stopped_ns = now
    elif now - self._stopped_ns >= TEST_STOP_HOLD_S * 1e9:
      self.slow_hint, self._stopped_ns, self._launch_ns = "testLaunch", None, now
    if self.slow_hint == "testLaunch" and (v_ego >= TEST_LAUNCH_END_SPEED or now - self._launch_ns >= TEST_LAUNCH_S * 1e9):
      self.slow_hint = "none"  # the model's from here

    # the creep: from the first roll after a standstill, until the radar's cruise is engaged again or the time is up
    if self.slow_hint == "creep":
      self.slow_hint = "none"
    if not driving or not creep_s or gas:
      self._stood, self._creep_ns = False, None
    elif v_ego < SLOW_HINT_STOPPED:
      self._stood, self._creep_ns = True, None
    elif self._stood:
      self._stood, self._creep_ns = False, now
    radar_in = self._radar_engaged_ns is not None and now - self._radar_engaged_ns < RADAR_SEEN_S * 1e9
    if self._creep_ns is not None and (radar_in or now - self._creep_ns >= creep_s * 1e9):
      self._creep_ns = None
    if self.slow_hint == "none" and self._creep_ns is not None:
      self.slow_hint = "creep"

    if self.slow_hint == "glide":
      self.hint_left = max(SLOW_HINT_GLIDE_S - (now - self._hint_ns) / 1e9, 0.)
    elif self.slow_hint == "testStop":
      self.hint_left = TEST_STOP_HOLD_S - (now - self._stopped_ns) / 1e9 if self._stopped_ns is not None else TEST_STOP_HOLD_S
    elif self.slow_hint == "creep":
      self.hint_left = max(creep_s - (now - self._creep_ns) / 1e9, 0.)
    else:
      self.hint_left = 0.

  def _hint_pressed(self, nanos: int, driving: bool, v_ego: float) -> None:
    if self.slow_hint == "glide" and nanos - self._hint_ns < SLOW_HINT_DOUBLE_S * 1e9:
      self.slow_hint = "stop"
    elif self.slow_hint != "none":
      self.slow_hint, self._creep_ns = "none", None  # pressed again: called off
    elif driving and v_ego > SLOW_HINT_MIN_SPEED:
      self.slow_hint, self._hint_ns = "glide", nanos

  def _button(self, name: str, pressed: bool, nanos: int, radar_owned: bool, test_stop: bool = False) -> None:
    since = self._pressed[name]
    if pressed and since is None:
      self._pressed[name] = nanos
      if name == "more":
        self._hold_done = False
    elif pressed and name == "more" and not self._hold_done and nanos - since >= TAKEOVER_HOLD_S * 1e9:
      self._hold_done = True
      # the car controller cancels the cruise engaged on the way out, the radar's or openpilot's
      self.want_openpilot = not self.want_openpilot
      self._requested_ns = nanos
    elif not pressed and since is not None:
      self._pressed[name] = None
      held_s = (nanos - since) / 1e9
      # short presses step the bars while openpilot has the bus; the stock radar handles them otherwise. In a race
      # test distance+ starts a test stop, or calls one and its launch off
      if test_stop and name == "more" and held_s < TAKEOVER_HOLD_S:
        self.slow_hint = "none" if self.slow_hint in ("testStop", "testLaunch") else "testStop"
        self._creep_ns = None
      elif radar_owned and name == "more" and held_s < TAKEOVER_HOLD_S:
        self.bars = min(self.bars + 1, 4)
      elif radar_owned and name == "less" and held_s < POLICE_HOLD_S:
        self.bars = max(self.bars - 1, 1)

  def owner(self, radar_owned: bool) -> str:
    """who controls speed: stock, takingOver, openpilot, handingBack or radarBooting, as custom.StockAcc.Owner"""
    if radar_owned:
      return "openpilot" if self.want_openpilot else "handingBack"
    if self.want_openpilot:
      return "takingOver"
    return "radarBooting" if self.radar_booting else "stock"

  @property
  def follow_time(self) -> float:
    return follow_time(self.bars)


class MazdaFollowBars:
  """The bars card keeps in MazdaFollowBars, for the planner's following time and the cluster. None off the Mazda"""
  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._bars = DEFAULT_BARS
    self._read_t = float('-inf')

  def bars(self) -> int | None:
    if not self.enabled:
      return None
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      bars = self._params.get("MazdaFollowBars", return_default=True)
      self._bars = bars if bars in FOLLOW_TIMES_S else DEFAULT_BARS
    return self._bars


class MazdaBlended:
  """MazdaLongBlended, the on-screen switch between the set-speed pull and blended, for the planner. False off the Mazda"""
  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._on = False
    self._read_t = float('-inf')

  def on(self) -> bool:
    if not self.enabled:
      return False
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      self._on = bool(self._params.get_bool("MazdaLongBlended"))
    return self._on


LONG_MODE_STACK, LONG_MODE_MODEL = 0, 1


class MazdaLongMode:
  """MazdaLongMode, the on-screen switch of how the Mazda's acceleration is arbitrated: 0 the stack (the MPC, cruise
  and the model, the lowest wins, with the pull or blend and the noise layers), 1 model-led (the model drives, the
  MPC a safety net). 0 off the Mazda"""
  MODES = 2

  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._mode = LONG_MODE_STACK
    self._read_t = float('-inf')

  def mode(self) -> int:
    if not self.enabled:
      return LONG_MODE_STACK
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      mode = self._params.get("MazdaLongMode", return_default=True)
      self._mode = mode if mode in range(self.MODES) else LONG_MODE_STACK
    return self._mode


STOCK_ACC_STOCK, STOCK_ACC_OP = 0, 1


class MazdaStockAccMode:
  """MazdaStockAccMode, the setting of who sets the acceleration while the stock radar has the bus and the driver's MRCC
  is engaged: 0 stock only, 1 stock+OP (opendbc radar_shadow.py: a copy with openpilot's acceleration follows each of
  the radar's CRZ_INFO frames, and the radar's hard braking keeps priority). False off the Mazda"""
  MODES = 2

  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._on = False
    self._read_t = float('-inf')

  def stock_op(self) -> bool:
    if not self.enabled:
      return False
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      self._on = self._params.get("MazdaStockAccMode", return_default=True) == STOCK_ACC_OP
    return self._on


class MazdaRadarProbe:
  """MazdaRadarProbe, developer only: probe the PCM's counter rule on CRZ_INFO with copies of the stock radar's frames
  (opendbc radar_probe.py). While set the radar keeps the bus, the driver's MRCC drives, and the route's log holds
  the answer. False off the Mazda"""
  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._on = False
    self._read_t = float('-inf')

  def on(self) -> bool:
    if not self.enabled:
      return False
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      self._on = bool(self._params.get_bool("MazdaRadarProbe"))
    return self._on


def parse_combo_request(value) -> tuple[int, int] | None:
  """MazdaCrzCtrlCombo's "sequence index", None when absent or malformed"""
  if isinstance(value, bytes):
    value = value.decode(errors="replace")
  try:
    seq, index = (int(x) for x in str(value).split())
  except (TypeError, ValueError):
    return None
  return seq, index


class MazdaAebReplay:
  """MazdaAebReplay, developer only: with the radar silenced and nothing engaged, a CANCEL press replays the radar's
  candidate AEB pulse in openpilot's CRZ_INFO and CRZ_CTRL (opendbc aeb_replay.py), under 20 km/h. False off the Mazda"""
  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._on = False
    self._read_t = float('-inf')
    self._request: tuple[int, int] | None = None
    self._request_t = float('-inf')
    self._last_index = -1
    self._last_moving_index = -1
    self._moving = False

  def on(self) -> bool:
    if not self.enabled:
      return False
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      self._on = bool(self._params.get_bool("MazdaAebReplay"))
      self._moving = bool(self._params.get_bool("MazdaCancelMoving"))
    return self._on

  def cancel_moving(self) -> bool:
    """MazdaCancelMoving, cleared at every start: CANCEL plays the lane departure combinations at any speed while
    openpilot isn't engaged, never the AEB pulse. Read with on()"""
    self.on()
    return self.enabled and self._moving

  def combo_request(self) -> tuple[int, int] | None:
    """The UI's latest CRZ_CTRL combination request (sequence, index), MazdaCrzCtrlCombo "sequence index", read at
    10 Hz. None off the Mazda, with the switch off, or before any"""
    if not self.on():
      return None
    t = time.monotonic()
    if t - self._request_t > 0.1:
      self._request_t = t
      self._request = parse_combo_request(self._params.get("MazdaCrzCtrlCombo"))
    return self._request

  def set_index(self, index: int) -> None:
    """Publish the current AEB ablation test_idx to MazdaCrzCtrlReplay for the UI to display."""
    if not self.on() or index == self._last_index:
      return
    self._last_index = index
    self._params.put("MazdaCrzCtrlReplay", str(index), block=False)

  def set_moving_index(self, index: int) -> None:
    """Publish the next of CANCEL's moving cycle (opendbc aeb_replay.MOVING_COMBOS) to MazdaCancelMovingIndex for the UI,
    while MazdaCancelMoving is on"""
    if not self.cancel_moving() or index == self._last_moving_index:
      return
    self._last_moving_index = index
    self._params.put("MazdaCancelMovingIndex", index, block=False)


STOP_INTERLEAVE_NAMES = {1: "STOPPING 0", 2: "duplicate"}


class MazdaStopInterleave:
  """MazdaStopInterleaveTest, developer only, cleared at every start: with the radar silenced, a second CRZ_INFO between
  openpilot's own while it holds a stop (opendbc stop_interleave.py). 1 its stop bits cleared, 2 an exact duplicate,
  0 or anything else off. 0 off the Mazda"""
  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._variant = 0
    self._read_t = float('-inf')

  def variant(self) -> int:
    if not self.enabled:
      return 0
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      v = self._params.get("MazdaStopInterleaveTest")
      self._variant = v if v in STOP_INTERLEAVE_NAMES else 0
    return self._variant


RACE_TEST_NAMES = {1: "m1 race", 2: "m2 hold silence", 3: "m3 radar first", 4: "m4 launch first", 5: "m5 stop bits kept",
                   6: "m6 bits, radar on", 7: "m7 own cruise", 8: "m8 rejoin", 9: "m9 radar acc off"}
RACE_TEST_CREEP_S = {7: 20., 8: 30., 9: 30.}  # opendbc radar_race.py OWN_CRUISE_MODES: every launch is a creep, for at most this long
RACE_TEST_FIRST_FRAME = (3, 4, 5, 6, 7, 8, 9)  # opendbc radar_race.py FIRST_FRAME_MODES: the launch on the plan's first frame asking to go


class MazdaRaceTest:
  """MazdaRaceTest, developer only, cleared at every start: while the radar keeps the bus, openpilot's own engaged
  CRZ_INFO behind each of the radar's frames instead of stock+OP's copy (opendbc radar_race.py). 1 that, 2 that and
  the radar silenced for the holds openpilot makes, 3 and 4 as 2 with the launch on the plan's first frame asking to
  go (3 the radar back before the launch, 4 the launch first), 5 as 4 with the stop bits kept on a hold the body has
  latched, 6 as 1 with those kept and the launch on the first frame, the radar never silenced, 7 as 4 with openpilot's
  CRZ_CTRL and standby frames behind a radar in standby, 8 as 7 with the cruise ended and resumed once so the restarted
  radar joins it, 0 or anything else off. 0 off the Mazda"""
  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._mode = 0
    self._read_t = float('-inf')

  def mode(self) -> int:
    if not self.enabled:
      return 0
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      v = self._params.get("MazdaRaceTest")
      self._mode = v if v in RACE_TEST_NAMES else 0
    return self._mode


class MazdaPlanBrake:
  """MazdaPlanBrake, the on-screen switch of the plan brake: 0 off, 1 gentle, 2 standard, 3 early, 4 late (gentle's
  profiles), for the planner. 0 off the Mazda"""
  MODES = 5

  def __init__(self, CP: car.CarParams, params):
    self.enabled = CP.brand == "mazda" and CP.openpilotLongitudinalControl
    self._params = params
    self._mode = 0
    self._read_t = float('-inf')

  def mode(self) -> int:
    if not self.enabled:
      return 0
    t = time.monotonic()
    if t - self._read_t > 1.:
      self._read_t = t
      mode = self._params.get("MazdaPlanBrake", return_default=True)
      self._mode = mode if mode in range(self.MODES) else 0
    return self._mode


class SwitchChime:
  """When to chime: "switched" once openpilot holds the radar or has handed it back, "ready" once the restarted stock
  radar takes SET again"""
  SWITCHED = {("takingOver", "openpilot"), ("openpilot", "handingBack"), ("openpilot", "radarBooting")}
  READY = {("radarBooting", "stock")}

  def __init__(self):
    self._owner = ""

  def update(self, owner: str) -> str | None:
    change = (self._owner, owner)
    self._owner = owner
    if change in self.SWITCHED:
      return "switched"
    return "ready" if change in self.READY else None
