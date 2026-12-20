import itertools

from opendbc.car.can_definitions import CanData
from opendbc.car.mazda import radar_race
from opendbc.car.structs import car
from openpilot.selfdrive.car.mazda_long import MazdaLong, MAZDA_CRZ_BTNS, MAZDA_CRZ_CTRL, MAZDA_CRZ_INFO, MAZDA_PT_BUS, POLICE_HOLD_S, \
                                             RACE_TEST_CREEP_S, \
                                             RACE_TEST_FIRST_FRAME, RACE_TEST_NAMES, SLOW_HINT_DOUBLE_S, SLOW_HINT_GLIDE_S, TAKEOVER_HOLD_S, \
                                             TEST_LAUNCH_END_SPEED, TEST_LAUNCH_S, TEST_STOP_HOLD_S, LEAD_LEVEL_EDGES_S, SwitchChime, follow_time, \
                                             lead_distance_level, parse_combo_request

DT_NS = 100_000_000  # CRZ_BTNS at 10 Hz


def btns(less: bool = False, more: bool = False, res: bool = False) -> CanData:
  # each button with its inverted copy: DISTANCE_LESS bit 7 / bit 8, DISTANCE_MORE bit 6 / bit 23, RES bit 2 / bit 19
  return CanData(MAZDA_CRZ_BTNS, bytes([0x80 * less | 0x40 * more | 0x04 * res, 0x01 * (not less), 0x80 * (not more) | 0x08 * (not res),
                                        0, 0, 0, 0, 0]), MAZDA_PT_BUS)


def crz_ctrl(setting: int) -> CanData:
  return CanData(MAZDA_CRZ_CTRL, bytes([0, 0, setting << 2, 0, 0, 0, 0, 0]), MAZDA_PT_BUS)


def crz_info(set_allowed: bool, engaged: bool = False) -> CanData:
  # the radar's own, idle: byte 4 0xc0, ACC_SET_ALLOWED adds 0x04, ACC_ACTIVE 0x02
  byte4 = 0xc0 | (0x04 if set_allowed else 0) | (0x02 if engaged else 0)
  return CanData(MAZDA_CRZ_INFO, bytes.fromhex("01ffe3ff") + bytes([byte4]) + bytes.fromhex("8000c0"), MAZDA_PT_BUS)


class Car:
  def __init__(self, bars: int = 4):
    self.ml = MazdaLong(car.CarParams(brand="mazda", openpilotLongitudinalControl=True), bars)
    self.t = 0
    self.enabled = False
    self.owned = False
    self.v = 0.
    self.gas = False
    self.stock_op = False
    self.test_stop = False
    self.creep_s = 0.

  def step(self, *frames: CanData, seconds: float = 0.1) -> None:
    for _ in range(round(seconds * 1e9 / DT_NS)):
      self.t += DT_NS
      self.ml.update([(self.t, list(frames))], self.enabled, self.owned, self.v, self.gas, self.stock_op, self.test_stop, self.creep_s)

  def press(self, less: bool = False, more: bool = False, held_s: float = 0.2) -> None:
    self.step(btns(less, more), seconds=held_s)
    self.step(btns())


def driving() -> Car:
  c = Car()
  c.enabled = c.owned = True
  c.v = 12.
  c.step()
  return c


def res(c: Car) -> None:
  c.step(btns(res=True), seconds=0.2)
  c.step(btns())


class TestSlowHint:
  def test_res_glides_twice_stops_again_calls_off(self):
    c = driving()
    res(c)
    assert c.ml.slow_hint == "glide"
    res(c)
    assert c.ml.slow_hint == "stop"
    c.step(seconds=SLOW_HINT_DOUBLE_S + 0.5)
    res(c)
    assert c.ml.slow_hint == "none"

  def test_glide_runs_out(self):
    c = driving()
    res(c)
    c.step(seconds=SLOW_HINT_GLIDE_S - 1.)
    assert c.ml.slow_hint == "glide"
    c.step(seconds=1.5)
    assert c.ml.slow_hint == "none"

  def test_a_slow_second_press_calls_the_glide_off_and_a_third_starts_another(self):
    c = driving()
    res(c)
    c.step(seconds=SLOW_HINT_GLIDE_S - 2.)
    assert 1.5 < c.ml.hint_left < 2.5
    res(c)
    assert c.ml.slow_hint == "none"
    assert c.ml.hint_left == 0.
    c.step(seconds=SLOW_HINT_DOUBLE_S + 0.5)
    res(c)
    assert c.ml.slow_hint == "glide"
    assert c.ml.hint_left > SLOW_HINT_GLIDE_S - 1.

  def test_stop_ends_at_the_hold(self):
    c = driving()
    res(c)
    res(c)
    c.v = 0.2
    c.step()
    assert c.ml.slow_hint == "none"

  def test_gas_or_disengaging_calls_it_off(self):
    for what in ("gas", "enabled"):
      c = driving()
      res(c)
      setattr(c, what, what == "gas")
      c.step()
      assert c.ml.slow_hint == "none"

  def test_not_at_a_stop_or_disengaged(self):
    c = driving()
    c.v = 0.5  # RES resumes from the hold
    res(c)
    assert c.ml.slow_hint == "none"
    c = Car()
    c.v = 12.
    res(c)
    assert c.ml.slow_hint == "none"


class TestSlowHintStockOp:
  """stock+OP: the radar has the bus, its MRCC is engaged, and openpilot sets the acceleration"""
  def stock_op(self) -> Car:
    c = Car()
    c.enabled = c.stock_op = True
    c.v = 12.
    c.step()
    return c

  def test_res_hints_as_when_openpilot_owns_the_radar(self):
    c = self.stock_op()
    res(c)
    assert c.ml.slow_hint == "glide"
    res(c)
    assert c.ml.slow_hint == "stop"
    c.v = 0.2
    c.step()
    assert c.ml.slow_hint == "none"

  def test_called_off_by_gas_disengaging_or_switching_to_stock_only(self):
    for what, value in (("gas", True), ("enabled", False), ("stock_op", False)):
      c = self.stock_op()
      res(c)
      setattr(c, what, value)
      c.step()
      assert c.ml.slow_hint == "none", what

  def test_no_hint_with_stock_only(self):
    c = Car()
    c.enabled = True  # the driver's MRCC, openpilot only steers
    c.v = 12.
    res(c)
    assert c.ml.slow_hint == "none"

  def test_the_distance_buttons_stay_the_radars(self):
    c = self.stock_op()
    c.press(more=True)
    c.press(less=True)
    assert c.ml.bars == 4  # stock steps its own setting, read back from CRZ_CTRL
    c.step(crz_ctrl(3))
    assert c.ml.bars == 2


class TestTestStop:
  """A race test runs: a short press of distance+ is a test stop"""
  def racing(self) -> Car:
    c = Car()
    c.enabled = c.stock_op = c.test_stop = True
    c.v = 12.
    c.step()
    return c

  def test_distance_more_stops_holds_and_launches(self):
    c = self.racing()
    c.press(more=True)
    assert c.ml.slow_hint == "testStop" and c.ml.hint_left == TEST_STOP_HOLD_S
    c.step(seconds=20.)
    assert c.ml.slow_hint == "testStop" and c.ml.hint_left == TEST_STOP_HOLD_S  # as long as the braking takes
    c.v = 0.2
    c.step(seconds=TEST_STOP_HOLD_S - 0.5)
    assert c.ml.slow_hint == "testStop" and 0. < c.ml.hint_left < 1.
    c.step(seconds=1.)
    assert c.ml.slow_hint == "testLaunch" and c.ml.hint_left == 0.  # the hold over: the launch replayed
    c.step(seconds=3.)
    c.v = TEST_LAUNCH_END_SPEED - 0.2
    c.step(seconds=2.)
    assert c.ml.slow_hint == "testLaunch"  # standing and rolling, until the car is under way
    c.v = TEST_LAUNCH_END_SPEED
    c.step()
    assert c.ml.slow_hint == "none"  # the model's from here

  def test_from_a_standstill(self):
    c = self.racing()
    c.v = 0.
    c.press(more=True)
    assert c.ml.slow_hint == "testStop"
    c.step(seconds=TEST_STOP_HOLD_S + 0.5)
    assert c.ml.slow_hint == "testLaunch"

  def test_a_launch_that_never_rolls_runs_out(self):
    c = self.racing()
    c.v = 0.
    c.press(more=True)
    c.step(seconds=TEST_STOP_HOLD_S + TEST_LAUNCH_S - 0.5)
    assert c.ml.slow_hint == "testLaunch"  # standing through it is no second hold
    c.step(seconds=1.)
    assert c.ml.slow_hint == "none"
    c.step(seconds=TEST_STOP_HOLD_S + 1.)
    assert c.ml.slow_hint == "none"  # and no second launch

  def test_every_launch_is_a_creep_until_the_radar_has_joined(self):
    for joined in (True, False):
      c = self.racing()
      c.creep_s = 20.
      assert c.ml.slow_hint == "none"  # under way: none
      c.v = 0.
      c.step(crz_info(False, engaged=True), seconds=3.)  # the radar's last frames before the hold's silence
      c.step(seconds=5.)
      assert c.ml.slow_hint == "none"
      c.v = 1.
      c.step(crz_info(False), seconds=19.)
      assert c.ml.slow_hint == "creep" and 0.5 < c.ml.hint_left < 1.5
      c.step(crz_info(False, engaged=True) if joined else crz_info(False), seconds=0.5)
      assert c.ml.slow_hint == ("none" if joined else "creep")
      c.step(crz_info(False), seconds=1.)
      assert c.ml.slow_hint == "none"  # the time is up, and no second creep without a standstill

  def test_no_creep_beside_an_engaged_radar_nor_outside_its_modes(self):
    for creep_s, frame in ((20., crz_info(False, engaged=True)), (0., crz_info(False))):
      c = self.racing()
      c.creep_s = creep_s
      c.v = 0.
      c.step(frame, seconds=3.)
      c.v = 1.
      c.step(frame, seconds=1.)
      assert c.ml.slow_hint == "none"

  def test_a_creep_called_off(self):
    for what in ("res", "gas", "disengaged", "more"):
      c = self.racing()
      c.creep_s = 20.
      c.v = 0.
      c.step(seconds=3.)
      c.v = 1.
      c.step(seconds=1.)
      assert c.ml.slow_hint == "creep"
      if what == "res":
        res(c)
      elif what == "gas":
        c.gas = True
        c.step()
        c.gas = False
      elif what == "disengaged":
        c.enabled = False
        c.step()
        c.enabled = True
      else:
        c.press(more=True)
      c.step(seconds=1.)
      assert c.ml.slow_hint == ("testStop" if what == "more" else "none"), what

  def test_a_test_launch_goes_over_into_the_creep(self):
    c = self.racing()
    c.creep_s = 20.
    c.v = 0.
    c.press(more=True)
    c.step(seconds=TEST_STOP_HOLD_S + 0.5)
    assert c.ml.slow_hint == "testLaunch"
    c.v = TEST_LAUNCH_END_SPEED
    c.step(seconds=1.)
    assert c.ml.slow_hint == "creep"

  def test_the_hold_starts_over_when_the_car_rolls(self):
    c = self.racing()
    c.press(more=True)
    for _ in range(2):
      c.v = 0.2
      c.step(seconds=TEST_STOP_HOLD_S - 1.)
      c.v = 0.5
      c.step()
    assert c.ml.slow_hint == "testStop" and c.ml.hint_left == TEST_STOP_HOLD_S

  def test_called_off(self):
    for what, launching in itertools.product(("more", "res", "gas", "disengaged", "race test off"), (False, True)):
      c = self.racing()
      c.press(more=True)
      c.v = 0.2
      c.step(seconds=TEST_STOP_HOLD_S + 1. if launching else 1.)
      assert c.ml.slow_hint == ("testLaunch" if launching else "testStop")
      if what == "more":
        c.press(more=True)
      elif what == "res":
        res(c)
      elif what == "gas":
        c.gas = True
      elif what == "disengaged":
        c.enabled = False
      else:
        c.test_stop = False
      c.step()
      assert c.ml.slow_hint == "none", (what, launching)

  def test_it_takes_no_bar_and_the_takeover_hold_is_no_press(self):
    c = self.racing()
    c.owned, c.ml.bars = True, 2
    c.press(more=True)
    assert c.ml.slow_hint == "testStop" and c.ml.bars == 2
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.5)
    assert c.ml.slow_hint == "testStop" and c.ml.want_openpilot  # the hold is the takeover's, the test stop stands

  def test_not_without_a_race_test_or_disengaged(self):
    c = self.racing()
    c.test_stop = False
    c.press(more=True)
    assert c.ml.slow_hint == "none"
    c = self.racing()
    c.enabled = False
    c.press(more=True)
    assert c.ml.slow_hint == "none"


class TestMazdaLong:
  def test_hold_distance_more_to_take_over(self):
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S - 0.3)
    assert not c.ml.want_openpilot
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert c.ml.want_openpilot

  def test_disengaging_keeps_openpilot(self):
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    c.owned = c.enabled = True
    c.step(seconds=1.)
    c.enabled = False
    c.step(seconds=5.)
    assert c.ml.want_openpilot and c.ml.owner(c.owned) == "openpilot"

  def test_hold_again_gives_it_back(self):
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert c.ml.owner(False) == "takingOver"
    c.owned = True
    assert c.ml.owner(c.owned) == "openpilot"
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert not c.ml.want_openpilot and c.ml.owner(c.owned) == "handingBack"
    assert c.ml.owner(False) == "stock"

  def test_hold_while_engaged_gives_it_back_at_once(self):
    # the car controller ends openpilot's cruise before it releases the radar
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    c.owned = c.enabled = True
    c.step(seconds=5.)
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert not c.ml.want_openpilot
    assert c.ml.owner(c.owned) == "handingBack"

  def test_second_hold_before_the_stop_calls_it_off(self):
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert not c.ml.want_openpilot

  def test_pending_takeover_times_out(self):
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    c.step(seconds=59.)
    assert c.ml.want_openpilot
    c.step(seconds=2.)
    assert not c.ml.want_openpilot

  def test_bars_step_like_stock_while_owned(self):
    c = Car(bars=4)
    c.owned = True
    c.press(more=True)
    assert c.ml.bars == 4  # no wrap at 4 bars
    for expected in (3, 2, 1, 1):
      c.press(less=True)
      assert c.ml.bars == expected
    c.press(more=True)
    assert c.ml.bars == 2
    assert c.ml.follow_time == follow_time(2) == 1.4

  def test_police_hold_doesnt_take_a_bar(self):
    c = Car(bars=4)
    c.owned = True
    c.press(less=True, held_s=POLICE_HOLD_S + 0.2)
    assert c.ml.bars == 4

  def test_takeover_hold_doesnt_add_a_bar(self):
    c = Car(bars=3)
    c.owned = True
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert c.ml.bars == 3

  def test_follows_the_stock_setting_until_owned(self):
    c = Car(bars=4)
    c.step(crz_ctrl(3))  # 2 bars
    assert c.ml.bars == 2
    c.step(crz_ctrl(0))  # cruise unavailable: keep the last
    assert c.ml.bars == 2
    c.press(less=True)  # the stock radar handles it
    assert c.ml.bars == 2
    c.owned = True
    c.step(crz_ctrl(1))  # the radar's last frames once we own the bus
    assert c.ml.bars == 2

  def test_lead_levels_follow_the_bars(self):
    assert [round(e, 3) for e in LEAD_LEVEL_EDGES_S] == [2.4, 2.0, 1.6, 1.25]
    # steady at a bar's following time shows that bar: four bars is level 2 ... one bar is level 5
    for bars, level in ((4, 2), (3, 3), (2, 4), (1, 5)):
      assert lead_distance_level(0, follow_time(bars)) == level
    assert lead_distance_level(0, 5.0) == 1
    assert lead_distance_level(0, 0.8) == 5

  def test_lead_level_hysteresis(self):
    assert lead_distance_level(2, 1.97) == 2  # under 2.0, within the hysteresis
    assert lead_distance_level(2, 1.93) == 3
    assert lead_distance_level(3, 2.03) == 3
    assert lead_distance_level(3, 2.07) == 2

  def test_lead_level_without_gap(self):
    c = Car()
    assert c.ml.lead_level(None) is None
    assert c.ml.lead_level(2.2) == 2
    assert c.ml.lead_level(1.97) == 2
    assert c.ml.lead_level(None) is None
    assert c.ml.lead_level(1.97) == 3  # a new lead starts fresh

  def handed_back(self) -> Car:
    c = Car()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    c.owned = True
    c.step()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    c.owned = False
    c.step()
    return c

  def test_radar_boots_until_it_takes_set(self):
    c = self.handed_back()
    assert c.ml.owner(c.owned) == "radarBooting"
    c.step(crz_info(False), seconds=12.)
    assert c.ml.owner(c.owned) == "radarBooting"
    c.step(crz_info(True))
    assert c.ml.owner(c.owned) == "stock"

  def test_radar_boot_times_out(self):
    c = self.handed_back()
    c.step(crz_info(False), seconds=59.)
    assert c.ml.radar_booting
    c.step(crz_info(False), seconds=2.)
    assert c.ml.owner(c.owned) == "stock"

  def test_no_boot_without_a_handback(self):
    c = Car()
    c.step(crz_info(False), seconds=5.)
    assert c.ml.owner(c.owned) == "stock"

  def test_takeover_while_booting(self):
    c = self.handed_back()
    c.press(more=True, held_s=TAKEOVER_HOLD_S + 0.2)
    assert c.ml.owner(c.owned) == "takingOver"

  def test_switch_chime(self):
    chime = SwitchChime()
    owners = ["stock", "takingOver", "takingOver", "openpilot", "openpilot", "handingBack", "radarBooting", "stock", "stock"]
    assert [chime.update(o) for o in owners] == [None, None, None, "switched", None, "switched", None, "ready", None]
    # a hand-back seen straight from openpilot to radarBooting chimes once too
    chime = SwitchChime()
    assert [chime.update(o) for o in ["openpilot", "radarBooting", "stock"]] == [None, "switched", "ready"]
    assert SwitchChime().update("openpilot") is None  # starting up as it was, not a switch

  def test_other_brands(self):
    ml = MazdaLong(car.CarParams(brand="toyota", openpilotLongitudinalControl=True))
    ml.update([(DT_NS, [btns(more=True)])], False, False)
    assert not ml.enabled and not ml.want_openpilot


class TestRaceTestModes:
  def test_the_labels_modes_are_opendbcs(self):
    modes = (radar_race.RACE, radar_race.HOLD_SILENCE, radar_race.RADAR_FIRST, radar_race.LAUNCH_FIRST, radar_race.STOP_BITS_KEPT,
             radar_race.STOP_BITS_RADAR_ON, radar_race.OWN_CRUISE, radar_race.REJOIN, radar_race.STANDBY_HOLD)
    assert tuple(RACE_TEST_NAMES) == modes == tuple(range(1, len(modes) + 1))
    assert RACE_TEST_FIRST_FRAME == radar_race.FIRST_FRAME_MODES
    assert tuple(RACE_TEST_CREEP_S) == radar_race.OWN_CRUISE_MODES


class TestComboRequest:
  def test_parses_sequence_and_index(self):
    assert parse_combo_request("12 3") == (12, 3)
    assert parse_combo_request(b"7 0") == (7, 0)

  def test_absent_or_malformed_is_none(self):
    for value in (None, "", "12", "a b", "1 2 3"):
      assert parse_combo_request(value) is None
