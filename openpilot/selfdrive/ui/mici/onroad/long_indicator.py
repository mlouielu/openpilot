import time

import numpy as np
import raylib_nb as rl
from opendbc.car.mazda.aeb_replay import CRZ_CTRL_COMBOS, MOVING_COMBOS, REPLAY_MAX_SPEED, AEB_ABLATION_SUITE
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.car.mazda_long import RACE_TEST_NAMES, STOP_INTERLEAVE_NAMES
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget


# debug: the Mazda's longitudinalSource at the top right of the camera view while openpilot controls its speed (it
# owns the radar, or stock+OP is switched on),
# what set the acceleration, after the way it's planned: "pull" (the set-speed pull), "blend" (blended) or "model"
# (model-led, the MPC a safety net). Tapping it cycles the three (MazdaLongBlended, MazdaLongMode). Under it the plan
# brake's mode, tapped through off, early, gentle, late and standard (MazdaPlanBrake), and under that, while a hint is
# armed, the glide's seconds left or the stop: the source says only who is binding, which isn't the hint whenever a
# lead or the pull asks for more
SOURCE_COLORS = {
  'model': (255, 255, 255),
  'pull': (51, 204, 102),  # the set speed lifted the model's request
  'cruise': (170, 170, 170),
  'glide': (80, 160, 255),  # cruise softened over the set speed
  'lead': (255, 170, 40),
  'closing': (190, 120, 255),  # gliding or braking gently for a lead it's closing in on at highway speed
  'curve': (255, 120, 200),  # slowing early for a bend ahead, e.g. an exit ramp
  'plan': (255, 90, 90),  # braking for a stop or slowdown the model's plan shows ahead
  'stop': (255, 60, 60),  # braking on through the last of a stop to the hold
  'hint': (255, 200, 60),  # the glide or stop asked for with RES
  'stock_op': (90, 220, 255),  # stock+OP: openpilot's acceleration goes out behind the live radar's frames
  'stock_op_ok': (120, 230, 140),  # its second line: the PCM follows the copy, pandad's polls held at the radar's frame
  'stock_op_low': (255, 60, 60),  # and the PCM takes the radar's own frames often, or the polls aren't held there
  'stock_op_radar': (255, 170, 40),  # and the radar is braking hard: its command has priority
  'no_sbs': (255, 60, 60),  # the stock collision braking is switched off
  'net': (255, 140, 100),  # model-led: the safety net limiting the MPC's braking for a lead to the kinematic need
}
LONG_MODE_MODEL = 1  # MazdaLongMode: 0 the stack (pull or blend), 1 model-led
PLAN_BRAKE_NAMES = ('plan off', 'plan gentle', 'plan std', 'plan early', 'plan late')  # by MazdaPlanBrake
PLAN_BRAKE_CYCLE = (0, 3, 1, 4, 2)  # tapped through: off, gentle's profiles from early to late, standard
PLAN_BRAKE_MODES = len(PLAN_BRAKE_NAMES)
PLAN_FONT_SIZE = 24
PLAN_GAP = 10  # px between the two labels
SOURCE_FONT_SIZE = 28
SOURCE_RIGHT = 56  # px from the camera view's right edge, clear of the confidence ball
SOURCE_TOP = 12
SOURCE_PAD = 6
SOURCE_TAP_PAD = 24  # px around the label that still counts as a tap on it
STOCK_OP_SHARE_LOW = 0.8  # under it the PCM status's second line turns red
_source_rect: rl.Rectangle | None = None  # where the label was last drawn, None while it isn't
_plan_rect: rl.Rectangle | None = None  # and the plan brake's


def _hit(r: rl.Rectangle | None, pos, pad_y: float) -> bool:
  return r is not None and (r.x - SOURCE_TAP_PAD <= pos.x <= r.x + r.width + SOURCE_TAP_PAD and
                            r.y - pad_y <= pos.y <= r.y + r.height + pad_y)


# developer only, with MazdaAebReplay on: a large button that plays CRZ_CTRL's display combinations, one per tap, and
# shows the one the next tap plays (opendbc aeb_replay.CRZ_CTRL_COMBOS), with the AEB case CANCEL runs next below
COMBO_BUTTON_W, COMBO_BUTTON_H, COMBO_BUTTON_MARGIN = 300, 118, 16
_combo_rect: rl.Rectangle | None = None
_combo_index = 0
_combo_seq = int(time.monotonic() * 1000) % 1_000_000_000  # a fresh start, never a request left from before
_combo_playing: tuple[int, float] | None = None  # (index, monotonic end) of the one last asked for
_combo_switch = (False, False, float('-inf'))  # MazdaAebReplay, MazdaCancelMoving, read once a second
_aeb_idx = (0, float('-inf'))  # (test_idx, monotonic read time)


def _read_combo_switches() -> None:
  global _combo_switch
  t = time.monotonic()
  if t - _combo_switch[2] > 1.:
    _combo_switch = (ui_state.params.get_bool("MazdaAebReplay"), ui_state.params.get_bool("MazdaCancelMoving"), t)


def _combo_switch_on() -> bool:
  _read_combo_switches()
  return _combo_switch[0]


def _cancel_moving_on() -> bool:
  _read_combo_switches()
  return _combo_switch[1]


def _combo_allowed() -> bool:
  """as the car controller allows it: openpilot has the radar's msgs, nothing engaged, slow, no gas"""
  cs = ui_state.sm["carState"]
  return (str(ui_state.sm["stockAcc"].owner) == "openpilot" and not ui_state.engaged and
          cs.vEgo <= REPLAY_MAX_SPEED and not cs.gasPressed)


def _read_aeb_idx() -> int:
  global _aeb_idx
  t = time.monotonic()
  if t - _aeb_idx[1] > 0.1:  # 10 Hz poll
    raw = ui_state.params.get("MazdaCrzCtrlReplay")
    try:
      idx = int(raw.decode() if isinstance(raw, bytes) else raw) % len(AEB_ABLATION_SUITE)
    except (AttributeError, TypeError, ValueError):
      idx = 0
    _aeb_idx = (idx, t)
  return _aeb_idx[0]


def combo_button_tapped(pos) -> bool:
  """A tap on the button plays the CRZ_CTRL combination it shows and moves it on to the next"""
  global _combo_index, _combo_seq, _combo_playing
  if not _hit(_combo_rect, pos, 0):
    return False
  now = time.monotonic()
  if _combo_allowed() and (_combo_playing is None or now >= _combo_playing[1]):
    _combo_seq += 1
    ui_state.params.put("MazdaCrzCtrlCombo", f"{_combo_seq} {_combo_index}")
    _combo_playing = (_combo_index, now + CRZ_CTRL_COMBOS[_combo_index].seconds)
    _combo_index = (_combo_index + 1) % len(CRZ_CTRL_COMBOS)
  return True


def _combo_bits(c) -> str:
  parts = [f"msg {c.msg}/{c.code}"] if (c.msg or c.code) else []
  if c.hands:
    parts.append(f"hands {c.hands}")
  if c.flags:
    parts.append(" ".join(f"b{n}" for n in range(64) if c.flags >> n & 1))
  if c.cam_flags or c.cam_clear:
    bits = " ".join(f"b{n}={c.cam_flags >> n & 1}" if c.cam_clear >> n & 1 else f"b{n}"
                    for n in range(64) if (c.cam_flags | c.cam_clear) >> n & 1)
    parts.append("0x440 " + bits)
  if c.lkas_ldw:
    parts.append("0x243 LDW")
  return "  ".join(parts)


def draw_combo_button(rect: rl.Rectangle) -> None:
  """The CRZ_CTRL button in the camera view's lower left, while MazdaAebReplay is on"""
  global _combo_rect
  _combo_rect = None
  if not (ui_state.started and _combo_switch_on()):
    return
  now = time.monotonic()
  playing = _combo_playing is not None and now < _combo_playing[1]
  allowed = _combo_allowed()
  _combo_rect = rl.Rectangle(rect.x + COMBO_BUTTON_MARGIN, rect.y + rect.height - COMBO_BUTTON_MARGIN - COMBO_BUTTON_H,
                             COMBO_BUTTON_W, COMBO_BUTTON_H)
  alpha = 1.0 if allowed else 0.45
  fill = (150, 60, 40) if playing else (30, 40, 50)
  rl.draw_rectangle_rounded(_combo_rect, 0.25, 8, rl.Color(*fill, round(220 * alpha)))
  rl.draw_rectangle_rounded_lines_ex(_combo_rect, 0.25, 8, 2, rl.Color(255, 255, 255, round(140 * alpha)))
  index = _combo_playing[0] if playing else _combo_index
  combo = CRZ_CTRL_COMBOS[index]
  bold, regular = gui_app.font(FontWeight.SEMI_BOLD), gui_app.font(FontWeight.ROMAN)
  white = rl.Color(255, 255, 255, round(255 * alpha))
  dim = rl.Color(255, 255, 255, round(170 * alpha))
  x, y = _combo_rect.x + 14, _combo_rect.y + 8
  head = f"{'playing' if playing else 'tap'}  {index + 1}/{len(CRZ_CTRL_COMBOS)}   CRZ_CTRL"
  rl.draw_text_ex(regular, head, rl.Vector2(x, y), 20, 0, dim)
  rl.draw_text_ex(bold, combo.name, rl.Vector2(x, y + 24), 26, 0, white)
  left = f"{_combo_playing[1] - now:.1f} s left" if playing else f"{_combo_bits(combo)}  {combo.seconds:g} s" if allowed \
    else "not allowed now"
  rl.draw_text_ex(regular, left, rl.Vector2(x, y + 56), 20, 0, dim)
  # CANCEL plays the moving CAM_LANEINFO combinations instead, never the AEB pulse then
  cancel = "0x440 combos (moving)" if _cancel_moving_on() else AEB_ABLATION_SUITE[_read_aeb_idx()].test_id
  rl.draw_text_ex(regular, f"CANCEL: {cancel}", rl.Vector2(x, y + 84), 20, 0, dim)

# developer only: MazdaStopInterleaveTest. Shown once the param is set this drive (cleared at every start), 0 too, and a
# tap cycles it off -> STOPPING 0 -> duplicate -> off
STOP_TEST_FONT_SIZE, STOP_TEST_PAD = 28, 14
_stop_test: tuple[int | None, float] = (None, float('-inf'))  # (MazdaStopInterleaveTest, monotonic read time)
_stop_rect: rl.Rectangle | None = None


def _read_stop_test() -> int | None:
  global _stop_test
  t = time.monotonic()
  if t - _stop_test[1] > 1.:
    v = ui_state.params.get("MazdaStopInterleaveTest")
    _stop_test = (None if v is None else v if v in STOP_INTERLEAVE_NAMES else 0, t)
  return _stop_test[0]


def draw_stop_test_label(rect: rl.Rectangle) -> None:
  """The variant that runs at openpilot's next stop with the radar silenced, in the camera view's top right"""
  global _stop_rect
  _stop_rect = None
  variant = _read_stop_test()
  if not ui_state.started or variant is None:
    return
  text = f"STOP TEST: {STOP_INTERLEAVE_NAMES.get(variant, 'off')}"
  font = gui_app.font(FontWeight.SEMI_BOLD)
  size = measure_text_cached(font, text, STOP_TEST_FONT_SIZE)
  _stop_rect = rl.Rectangle(rect.x + rect.width - size.x - 2 * STOP_TEST_PAD - COMBO_BUTTON_MARGIN,
                            rect.y + COMBO_BUTTON_MARGIN, size.x + 2 * STOP_TEST_PAD, size.y + STOP_TEST_PAD)
  fill = (150, 60, 40) if variant else (30, 40, 50)
  rl.draw_rectangle_rounded(_stop_rect, 0.3, 8, rl.Color(*fill, 220))
  rl.draw_rectangle_rounded_lines_ex(_stop_rect, 0.3, 8, 2, rl.Color(255, 255, 255, 140))
  rl.draw_text_ex(font, text, rl.Vector2(_stop_rect.x + STOP_TEST_PAD, _stop_rect.y + STOP_TEST_PAD / 2),
                  STOP_TEST_FONT_SIZE, 0, rl.WHITE)


_moving_index = (0, float('-inf'))  # (MazdaCancelMovingIndex, monotonic read time)


def draw_cancel_moving_label(rect: rl.Rectangle) -> None:
  """Developer only: while MazdaCancelMoving is on, the CAM_LANEINFO combination the next CANCEL press plays, in the
  camera view's top right under the stop test label"""
  global _moving_index
  if not (ui_state.started and _cancel_moving_on()):
    return
  t = time.monotonic()
  if t - _moving_index[1] > 0.2:
    v = ui_state.params.get("MazdaCancelMovingIndex")
    _moving_index = (v if isinstance(v, int) and 0 <= v < len(MOVING_COMBOS) else 0, t)
  i = _moving_index[0]
  text = f"CANCEL next {i + 1}/{len(MOVING_COMBOS)}: {MOVING_COMBOS[i].name}"
  font = gui_app.font(FontWeight.SEMI_BOLD)
  size = measure_text_cached(font, text, STOP_TEST_FONT_SIZE)
  top = (_stop_rect.y + _stop_rect.height + COMBO_BUTTON_MARGIN / 2) if _stop_rect is not None else rect.y + COMBO_BUTTON_MARGIN
  box = rl.Rectangle(rect.x + rect.width - size.x - 2 * STOP_TEST_PAD - COMBO_BUTTON_MARGIN, top,
                     size.x + 2 * STOP_TEST_PAD, size.y + STOP_TEST_PAD)
  rl.draw_rectangle_rounded(box, 0.3, 8, rl.Color(30, 40, 50, 220))
  rl.draw_rectangle_rounded_lines_ex(box, 0.3, 8, 2, rl.Color(255, 255, 255, 140))
  rl.draw_text_ex(font, text, rl.Vector2(box.x + STOP_TEST_PAD, box.y + STOP_TEST_PAD / 2), STOP_TEST_FONT_SIZE, 0,
                  rl.WHITE)


def stop_test_tapped(pos) -> bool:
  """A tap on the label moves the stop test on to the next variant"""
  global _stop_test
  if not _hit(_stop_rect, pos, 0) or _stop_test[0] is None:
    return False
  nxt = (_stop_test[0] + 1) % (len(STOP_INTERLEAVE_NAMES) + 1)
  ui_state.params.put("MazdaStopInterleaveTest", nxt)
  _stop_test = (nxt, time.monotonic())
  return True


# developer only: MazdaRaceTest (cleared at every start). In the camera view's lower left on the Mazda with openpilot
# longitudinal, above the CRZ_CTRL button when that shows, and a tap cycles it off -> m1 -> ... -> m8 -> off
_race_test: tuple[int, float] = (0, float('-inf'))  # (MazdaRaceTest, monotonic read time)
_race_rect: rl.Rectangle | None = None


def _read_race_test() -> int:
  global _race_test
  t = time.monotonic()
  if t - _race_test[1] > 1.:
    v = ui_state.params.get("MazdaRaceTest")
    _race_test = (v if v in RACE_TEST_NAMES else 0, t)
  return _race_test[0]


def draw_race_test_label(rect: rl.Rectangle) -> None:
  """The race test that runs while the radar keeps the bus: off or m1 to m8"""
  global _race_rect
  _race_rect = None
  if not (ui_state.started and ui_state.sm['stockAcc'].followBars > 0):
    return
  mode = _read_race_test()
  text = f"RACE TEST: {RACE_TEST_NAMES.get(mode, 'off')}"
  font = gui_app.font(FontWeight.SEMI_BOLD)
  size = measure_text_cached(font, text, STOP_TEST_FONT_SIZE)
  height = size.y + STOP_TEST_PAD
  bottom = _combo_rect.y if _combo_rect is not None else rect.y + rect.height
  _race_rect = rl.Rectangle(rect.x + COMBO_BUTTON_MARGIN, bottom - COMBO_BUTTON_MARGIN - height,
                            size.x + 2 * STOP_TEST_PAD, height)
  fill = (150, 60, 40) if mode else (30, 40, 50)
  rl.draw_rectangle_rounded(_race_rect, 0.3, 8, rl.Color(*fill, 220))
  rl.draw_rectangle_rounded_lines_ex(_race_rect, 0.3, 8, 2, rl.Color(255, 255, 255, 140))
  rl.draw_text_ex(font, text, rl.Vector2(_race_rect.x + STOP_TEST_PAD, _race_rect.y + STOP_TEST_PAD / 2),
                  STOP_TEST_FONT_SIZE, 0, rl.WHITE)


def race_test_tapped(pos) -> bool:
  """A tap on the label moves the race test on to the next mode"""
  global _race_test
  if not _hit(_race_rect, pos, 0):
    return False
  nxt = (_race_test[0] + 1) % (len(RACE_TEST_NAMES) + 1)
  ui_state.params.put("MazdaRaceTest", nxt)
  _race_test = (nxt, time.monotonic())
  return True


def long_source_tapped(pos) -> bool:
  """A tap on the source label cycles the set-speed pull, blended and model-led, on the plan brake's steps its mode"""
  if combo_button_tapped(pos) or stop_test_tapped(pos) or race_test_tapped(pos):
    return True
  pad_y = PLAN_GAP / 2  # the labels are near each other: each takes its half of the gap
  if _hit(_plan_rect, pos, pad_y):
    mode = ui_state.sm["longitudinalSource"].planBrakeMode
    i = PLAN_BRAKE_CYCLE.index(mode) if mode in PLAN_BRAKE_CYCLE else 0
    ui_state.params.put("MazdaPlanBrake", PLAN_BRAKE_CYCLE[(i + 1) % len(PLAN_BRAKE_CYCLE)])
    return True
  if not _hit(_source_rect, pos, SOURCE_TAP_PAD if _plan_rect is None else pad_y):
    return False
  long_source = ui_state.sm["longitudinalSource"]
  if long_source.longMode == LONG_MODE_MODEL:  # model -> pull
    ui_state.params.put("MazdaLongMode", 0)
    ui_state.params.put_bool("MazdaLongBlended", False)
  elif long_source.blended:  # blend -> model
    ui_state.params.put("MazdaLongMode", LONG_MODE_MODEL)
  else:  # pull -> blend
    ui_state.params.put_bool("MazdaLongBlended", True)
  return True


def stock_op_status(stock_acc, can_align: str = 'off') -> list[tuple[str, str]]:
  """The PCM status of stock+OP, two lines of (text, SOURCE_COLORS key), none while no copy goes out. The first names
  the mode, or says that the radar's hard braking has priority. The second is how well the copy gets through: the
  share of cycles the PCM followed it, read from its own ACCEL_REQUEST (-- while nothing tells the two commands
  apart), and whether pandad's polls are held at the radar's frame (can_align, PandaState.canAlign), without which
  the copy is late in stretches. Red for a low share or no sync"""
  if not stock_acc.radarShadow:
    return []
  share = stock_acc.radarShadowPcmShare
  sync = can_align == 'sync'
  ok = sync and not 0 <= share < STOCK_OP_SHARE_LOW
  second = (f"{round(share * 100)}%" if share >= 0 else "--") + (" · sync" if sync else " · no sync")
  first = ("radar brake", 'stock_op_radar') if stock_acc.radarShadowPriority else ("stock+OP", 'stock_op')
  return [first, (second, 'stock_op_ok' if ok else 'stock_op_low')]


def draw_long_source(rect: rl.Rectangle) -> None:
  """The source label for the camera view in rect"""
  global _source_rect, _plan_rect
  _source_rect = _plan_rect = None
  stock_acc = ui_state.sm['stockAcc']
  # openpilot plans the speed: it owns the radar, or stock+OP is switched on and the radar has the bus
  owner = str(stock_acc.owner)
  planning = owner == 'openpilot' or (owner == 'stock' and stock_acc.radarShadowArmed)
  if not (ui_state.started and stock_acc.followBars > 0 and planning and ui_state.received_since_started('longitudinalSource')):
    return
  long_source = ui_state.sm['longitudinalSource']
  source = str(long_source.source)
  way = 'model' if long_source.longMode == LONG_MODE_MODEL else 'blend' if long_source.blended else 'pull'
  text = f"{way} · {source}"
  font = gui_app.font(FontWeight.SEMI_BOLD)
  size = measure_text_cached(font, text, SOURCE_FONT_SIZE)
  x = rect.x + rect.width - SOURCE_RIGHT - size.x
  y = rect.y + SOURCE_TOP
  alpha = 1.0 if ui_state.status != UIStatus.DISENGAGED else 0.5
  _source_rect = rl.Rectangle(x - SOURCE_PAD, y - SOURCE_PAD / 2, size.x + 2 * SOURCE_PAD, size.y + SOURCE_PAD)
  rl.draw_rectangle_rounded(_source_rect, 0.5, 8, rl.Color(0, 0, 0, round(160 * alpha)))
  r, g, b = SOURCE_COLORS.get(source, SOURCE_COLORS['model'])
  rl.draw_text_ex(font, text, rl.Vector2(x, y), SOURCE_FONT_SIZE, 0, rl.Color(r, g, b, round(255 * alpha)))

  mode = min(long_source.planBrakeMode, PLAN_BRAKE_MODES - 1)
  text = PLAN_BRAKE_NAMES[mode]
  size = measure_text_cached(font, text, PLAN_FONT_SIZE)
  x = rect.x + rect.width - SOURCE_RIGHT - size.x
  y = _source_rect.y + _source_rect.height + PLAN_GAP + SOURCE_PAD / 2
  _plan_rect = rl.Rectangle(x - SOURCE_PAD, y - SOURCE_PAD / 2, size.x + 2 * SOURCE_PAD, size.y + SOURCE_PAD)
  rl.draw_rectangle_rounded(_plan_rect, 0.5, 8, rl.Color(0, 0, 0, round(160 * alpha)))
  r, g, b = SOURCE_COLORS['plan'] if mode else SOURCE_COLORS['cruise']
  rl.draw_text_ex(font, text, rl.Vector2(x, y), PLAN_FONT_SIZE, 0, rl.Color(r, g, b, round(255 * alpha)))

  # under them, one small line each: stock+OP's PCM status (two) while its copies go out, a warning while the radar has the
  # bus with its collision braking (SBS) switched off, the reason to keep it alive, and the hint's state while one is
  # armed, whichever source is binding: the glide's seconds left, the stop, or the test stop and what is left of its hold
  lines = []
  panda_states = ui_state.sm['pandaStates']
  lines.extend(stock_op_status(stock_acc, str(panda_states[0].canAlign) if len(panda_states) > 0 else 'off'))
  if owner == 'stock' and stock_acc.sbsOff:
    lines.append(("no SBS", 'no_sbs'))
  hint = str(stock_acc.slowHint)
  if hint != 'none':
    left = f"{stock_acc.slowHintLeft:.0f} s"
    lines.append(({'glide': f"glide {left}", 'testStop': f"test stop {left}", 'testLaunch': "test launch", 'creep': f"creep {left}"}.get(hint, 'stop'), 'hint'))
  above = _plan_rect
  for text, color in lines:
    size = measure_text_cached(font, text, PLAN_FONT_SIZE)
    x = rect.x + rect.width - SOURCE_RIGHT - size.x
    y = above.y + above.height + PLAN_GAP + SOURCE_PAD / 2
    above = rl.Rectangle(x - SOURCE_PAD, y - SOURCE_PAD / 2, size.x + 2 * SOURCE_PAD, size.y + SOURCE_PAD)
    rl.draw_rectangle_rounded(above, 0.5, 8, rl.Color(0, 0, 0, round(160 * alpha)))
    r, g, b = SOURCE_COLORS[color]
    rl.draw_text_ex(font, text, rl.Vector2(x, y), PLAN_FONT_SIZE, 0, rl.Color(r, g, b, round(255 * alpha)))


class LongIndicator(Widget):
  def __init__(self):
    super().__init__()
    self._icons = [(self._texture('car', 40, 31), 96), (self._texture('distance_1', 33, 8), 123),
                   (self._texture('distance_2', 40, 9), 138), (self._texture('distance_3', 48, 10), 155),
                   (self._texture('distance_3', 56, 11), 173)]  # the 4th bar, only on cars with 4 (the Mazda)
    self._lit_filters = [FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps) for _ in self._icons]
    self._alpha_filter = FirstOrderFilter(np.zeros(2), 0.05, 1 / gui_app.target_fps)
    self._status = StatusFade(0.1)
    self._txt_speed_dial = self._texture('speed_dial', 56, 48)
    self._should_draw = self._has_lead = False

  @staticmethod
  def _texture(name: str, width: int, height: int) -> rl.Texture:
    return gui_app.texture(f'icons_mici/longitudinal/{name}.png', width, height, keep_aspect_ratio=False)

  def set_should_draw(self, should_draw: bool):
    self._should_draw = should_draw

  def set_has_lead(self, has_lead: bool):
    self._has_lead = has_lead

  def _render(self, rect: rl.Rectangle) -> None:
    long = ui_state.has_longitudinal_control
    # where the car switches between its stock ACC and openpilot, show the one in control: the dial for stock, the
    # bars for openpilot, blinking while it switches, and the dial breathing slowly while the stock radar restarts
    stock_acc = ui_state.sm['stockAcc']
    switchable = ui_state.started and stock_acc.followBars > 0
    blink = 1.
    if switchable:
      owner = str(stock_acc.owner)
      long = owner in ('openpilot', 'takingOver')
      if owner in ('takingOver', 'handingBack'):
        blink = 0.3 + 0.7 * (0.5 + 0.5 * np.cos(rl.get_time() * 6.))
      elif owner == 'radarBooting':
        blink = 0.15 + 0.45 * (0.5 + 0.5 * np.cos(rl.get_time() * 2.))
    dial_alpha, icons_alpha = (self._alpha_filter.update(np.array([not long, long]) * self._should_draw) * blink).tolist()
    disengaged = self._status.weight(UIStatus.DISENGAGED)
    dial_rect = rl.Rectangle(rect.x - 2, rect.y, rect.width, rect.height)
    self._draw_centered(self._txt_speed_dial, dial_rect, 120, (0.9 - (0.9 - DIMMED_ICON_ALPHA) * disengaged) * dial_alpha)

    live = ui_state.started and ui_state.received_since_started('selfdriveState')
    personality = ui_state.sm['selfdriveState'].personality.raw if live else ui_state.personality_param
    lit_alpha = 0.9 + (0.63 - 0.9) * disengaged
    bars = stock_acc.followBars if switchable else personality + 1
    for i, ((txt, y), f) in enumerate(zip(self._icons, self._lit_filters, strict=True)):
      if i == 4 and not switchable:
        continue
      lit = f.update(self._has_lead if i == 0 else i <= bars)
      self._draw_centered(txt, rect, y, (0.35 + (lit_alpha - 0.35) * lit) * icons_alpha)


  @staticmethod
  def _draw_centered(texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float) -> None:
    pos = rl.Vector2(rect.x + (rect.width - texture.width) / 2, rect.y + y - texture.height / 2)
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha)))
