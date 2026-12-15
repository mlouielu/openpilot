import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget


# debug: the Mazda's longitudinalSource at the top right of the camera view while openpilot controls its speed,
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
  'net': (255, 140, 100),  # model-led: the safety net limiting the MPC's braking for a lead to the kinematic need
  'acceptance': (255, 80, 255),  # developer: the PCM counter/checksum acceptance probe is injecting on bus 0
  'shadow': (90, 220, 255),  # openpilot's acceleration goes out behind the live radar's frames
  'shadow_radar': (255, 170, 40),  # and the radar is braking hard: its command has priority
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
_source_rect: rl.Rectangle | None = None  # where the label was last drawn, None while it isn't
_plan_rect: rl.Rectangle | None = None  # and the plan brake's


def _hit(r: rl.Rectangle | None, pos, pad_y: float) -> bool:
  return r is not None and (r.x - SOURCE_TAP_PAD <= pos.x <= r.x + r.width + SOURCE_TAP_PAD and
                            r.y - pad_y <= pos.y <= r.y + r.height + pad_y)


def long_source_tapped(pos) -> bool:
  """A tap on the source label cycles the set-speed pull, blended and model-led, on the plan brake's steps its mode"""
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


def draw_long_source(rect: rl.Rectangle) -> None:
  """The source label for the camera view in rect"""
  global _source_rect, _plan_rect
  _source_rect = _plan_rect = None
  stock_acc = ui_state.sm['stockAcc']
  if not (ui_state.started and stock_acc.followBars > 0 and str(stock_acc.owner) == 'openpilot' and
          ui_state.received_since_started('longitudinalSource')):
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

  # the hint's state while one is armed, whichever source is binding: the glide's seconds left, or the stop
  hint = str(stock_acc.slowHint)
  if hint != 'none':
    text = f"glide {stock_acc.slowHintLeft:.0f} s" if hint == 'glide' else 'stop'
    _draw_stacked_label(font, text, rect, _plan_rect, SOURCE_COLORS['hint'], alpha)


ACCEPTANCE_FONT_SIZE = 32
VERDICT_BLINK_S = 0.6    # how long a new verdict blinks
VERDICT_BLINK_HZ = 12.   # flashes per second while it does
VERDICT_DOT_R = 12
VERDICT_GREEN = (60, 220, 90)
VERDICT_RED = (255, 60, 60)
_verdict_seen = 0              # the verdict count last drawn
_verdict_t = float('-inf')     # when it changed


SHADOW_SHARE_LOW = 0.8  # under it the banner turns red: the radar's own frames get through often


def draw_shadow_status(rect: rl.Rectangle) -> None:
  """A top-center banner while the radar shadow switch is on: dim when armed (the stock radar drives alone), bright
  while openpilot's acceleration goes out behind the radar's frames, amber while the radar's hard braking has priority"""
  stock_acc = ui_state.sm['stockAcc']
  if not (ui_state.started and stock_acc.radarShadowArmed):
    return
  active = stock_acc.radarShadow
  if active and stock_acc.radarShadowPriority:
    text, color = "RADAR BRAKING", SOURCE_COLORS['shadow_radar']
  elif active:
    text, color = "OP ACC + RADAR", SOURCE_COLORS['shadow']
  else:
    text, color = "radar shadow armed", (210, 210, 130)
  # whose command the PCM followed over the last second, from its own ACCEL_REQUEST: the part that was openpilot's.
  # "PCM ?" while it can't be told: the two commands agree, or the car is stopped
  share = stock_acc.radarShadowPcmShare
  if active:
    text += f"  PCM {round(share * 100)}%" if share >= 0 else "  PCM ?"
    if 0 <= share < SHADOW_SHARE_LOW:
      color = VERDICT_RED
  font = gui_app.font(FontWeight.BOLD if active else FontWeight.MEDIUM)
  size = measure_text_cached(font, text, ACCEPTANCE_FONT_SIZE)
  pad = SOURCE_PAD * 2
  x = rect.x + (rect.width - size.x) / 2
  # under the acceptance banner when that one shows too
  y = rect.y + 24 + ((size.y + 2 * pad) if stock_acc.acceptanceProbeArmed else 0)
  box = rl.Rectangle(x - pad, y - pad / 2, size.x + 2 * pad, size.y + pad)
  rl.draw_rectangle_rounded(box, 0.4, 8, rl.Color(0, 0, 0, 190))
  rl.draw_text_ex(font, text, rl.Vector2(x, y), ACCEPTANCE_FONT_SIZE, 0, rl.Color(*color, 255))


def draw_acceptance_status(rect: rl.Rectangle) -> None:
  """Developer: a top-center banner whenever the acceptance probe switch is on, drawn regardless of who owns the
  radar, so you can tell armed from injecting even while stock ACC is holding the stop (the probe can't run then,
  since it needs openpilot to own the radar). Beside it, a light for each judged frame under test"""
  global _verdict_seen, _verdict_t
  stock_acc = ui_state.sm['stockAcc']
  if not (ui_state.started and stock_acc.acceptanceProbeArmed):
    return
  injecting = stock_acc.acceptanceProbe
  text = "ACCEPTANCE ACTIVE" if injecting else "acceptance armed"
  font = gui_app.font(FontWeight.BOLD if injecting else FontWeight.MEDIUM)
  size = measure_text_cached(font, text, ACCEPTANCE_FONT_SIZE)
  x = rect.x + (rect.width - size.x) / 2
  y = rect.y + 24
  pad = SOURCE_PAD * 2
  box = rl.Rectangle(x - pad, y - pad / 2, size.x + 2 * pad, size.y + pad)
  rl.draw_rectangle_rounded(box, 0.4, 8, rl.Color(0, 0, 0, 190))
  r, g, b = SOURCE_COLORS['acceptance'] if injecting else (210, 210, 130)
  rl.draw_text_ex(font, text, rl.Vector2(x, y), ACCEPTANCE_FONT_SIZE, 0, rl.Color(r, g, b, 255))

  # the latest judged test: flashes green (ACCEL_REQUEST dipped: for a step, the frame was accepted) or red (flat) as the
  # verdict arrives, then stays as a dim dot with the test's name beside it. A red is often the answer (step+0, checksum,
  # some pairs), not a fault; step+1, the control, must be green, or the read itself is broken
  count = stock_acc.acceptanceVerdictCount
  if count == 0 or stock_acc.acceptanceVerdictTest == 0:
    return
  now = rl.get_time()
  if count != _verdict_seen:
    _verdict_seen, _verdict_t = count, now
  age = now - _verdict_t
  if age < VERDICT_BLINK_S:
    alpha = 1.0 if int(age * VERDICT_BLINK_HZ * 2) % 2 == 0 else 0.15
  else:
    alpha = 0.45
  r, g, b = VERDICT_GREEN if stock_acc.acceptanceVerdictDipped else VERDICT_RED
  color = rl.Color(r, g, b, round(255 * alpha))
  cx = box.x + box.width + pad + VERDICT_DOT_R
  cy = box.y + box.height / 2
  rl.draw_circle(int(cx), int(cy), VERDICT_DOT_R, color)
  label = stock_acc.acceptanceVerdictName or '?'
  label_font = gui_app.font(FontWeight.MEDIUM)
  label_size = measure_text_cached(label_font, label, PLAN_FONT_SIZE)
  rl.draw_text_ex(label_font, label, rl.Vector2(cx + VERDICT_DOT_R + 8, cy - label_size.y / 2), PLAN_FONT_SIZE, 0, color)


def _draw_stacked_label(font, text: str, rect: rl.Rectangle, above: rl.Rectangle, color, alpha: float) -> rl.Rectangle:
  """A label in the debug stack, below `above`; returns its rect so the next can stack under it"""
  size = measure_text_cached(font, text, PLAN_FONT_SIZE)
  x = rect.x + rect.width - SOURCE_RIGHT - size.x
  y = above.y + above.height + PLAN_GAP + SOURCE_PAD / 2
  label = rl.Rectangle(x - SOURCE_PAD, y - SOURCE_PAD / 2, size.x + 2 * SOURCE_PAD, size.y + SOURCE_PAD)
  rl.draw_rectangle_rounded(label, 0.5, 8, rl.Color(0, 0, 0, round(160 * alpha)))
  r, g, b = color
  rl.draw_text_ex(font, text, rl.Vector2(x, y), PLAN_FONT_SIZE, 0, rl.Color(r, g, b, round(255 * alpha)))
  return label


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
