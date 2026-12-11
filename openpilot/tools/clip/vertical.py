"""A 1080x1920 story layout: clock on top, the rendered clip (and optionally the cabin camera) below it, then the driver panel,
sized for a phone."""
import os
import subprocess
from importlib.resources import files

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from openpilot.tools.clip.driver_overlay import BLUE, DARK, GRAY, GREEN, LIGHTGRAY, RED, SALMON, WHITE, YELLOW, DriverOverlay, arrow_lines, wheel_lines
from openpilot.tools.replay.audio_player import pcm_ffmpeg

W, H = 1080, 1920
MARGIN = 48
SAFE_TOP = 220  # stories draw the progress bar and profile name above this, and the reply box over the bottom ~220 px
BG, BOX = (12, 12, 14), (30, 30, 34)
CABIN_H = 400  # a 2.7:1 band of the cabin camera, around the driver
FONT_DIR = files("openpilot.selfdrive").joinpath("assets", "fonts")


def font(name, size):
  return ImageFont.truetype(str(FONT_DIR.joinpath(name)), size)


class Story:
  def __init__(self, video_w, video_h, overlay=None, title=None, metric=False, cabin=False):
    self.video_h = int(round(W * video_h / video_w / 2)) * 2
    self.overlay, self.title, self.metric, self.cabin = overlay, title, metric, cabin
    # with the cabin camera there's less room: a smaller header and a compact panel
    self.header = 380 if cabin else 420
    self.video_y = self.header
    self.cabin_y = self.video_y + self.video_h if cabin else None
    self.panel_y = self.video_y + self.video_h + (CABIN_H if cabin else 0) + 20

    self.clock_font = font("JetBrainsMono-Medium.ttf", 90 if cabin else 110)
    self.title_font = font("Inter-SemiBold.ttf", 46 if cabin else 52)
    self.speed_font = font("Inter-Bold.ttf", 110 if cabin else 190)
    self.label_font = font("Inter-SemiBold.ttf", 44 if cabin else 58)
    self.small_font = font("Inter-Medium.ttf", 40 if cabin else 50)
    self.reaction_fonts = [font("Inter-Bold.ttf", s) for s in ((44, 40, 36, 32) if cabin else (56, 50, 44, 38))]
    self.indicator_font = font("Inter-SemiBold.ttf", 40)

  def frame(self, t) -> bytes:
    """RGBA, laid over the videos: clear where they show, except for the indicators along the bottom of the road video"""
    img = Image.new("RGBA", (W, H), (*BG, 255))
    d = ImageDraw.Draw(img)
    d.rectangle((0, self.video_y, W - 1, self.video_y + self.video_h - 1), fill=(0, 0, 0, 0))
    if self.cabin_y is not None:
      d.rectangle((0, self.cabin_y, W - 1, self.cabin_y + CABIN_H - 1), fill=(0, 0, 0, 0))

    if self.title:
      d.text((W // 2, SAFE_TOP), self.title, font=self.title_font, fill=WHITE, anchor="mt")
    ms = round(t * 1000)
    d.text((W // 2, self.header - 20), f"{ms // 60000:02d}:{ms % 60000 / 1000:06.3f}", font=self.clock_font, fill=WHITE, anchor="mb")

    if self.overlay is not None:
      self._indicators(d, self.overlay.state(t, self.metric), self.video_y + self.video_h - 112)
      if self.cabin:
        self._compact_panel(d, self.overlay, t, self.panel_y)
      else:
        self._panel(d, self.overlay, t, self.panel_y)
    return img.tobytes()

  def _indicators(self, d, st, y):
    """turn signals, steering wheel and brake light on a pill, like a dashboard"""
    w, h = 660, 96
    x0 = (W - w) // 2
    d.rounded_rectangle((x0, y, x0 + w, y + h), radius=h // 2, fill=(0, 0, 0, 160))
    cy = y + h // 2
    for left, ax in ((True, x0 + 66), (False, x0 + w - 66)):
      on = st['left'] if left else st['right']
      for x_0, y_0, x_1, y_1 in arrow_lines(ax, cy, 56, left):
        d.line((x_0, y_0, x_1, y_1), fill=GREEN if on else DARK, width=11, joint="curve")
    r, cx = 34, x0 + 170
    d.ellipse((cx - r, cy - r, cx + r, cy + r), outline=WHITE, width=7)
    spokes, (mx, my) = wheel_lines(cx, cy, r - 3, st['steer'])
    for x_0, y_0, x_1, y_1 in spokes:
      d.line((x_0, y_0, x_1, y_1), fill=WHITE, width=6)
    d.ellipse((mx - 7, my - 7, mx + 7, my + 7), fill=YELLOW)
    d.text((cx + r + 14, cy), f"{st['steer']:+.0f}°", font=self.indicator_font, fill=WHITE, anchor="lm")
    d.rounded_rectangle((x0 + 380, cy - 16, x0 + 530, cy + 16), radius=16, fill=RED if st['brake_light'] else DARK)

  def _reaction_font(self, d, overlay: DriverOverlay):
    # the largest size that fits every line, so it doesn't jump as lines appear
    final = overlay.reaction_lines(np.inf)
    return next((f for f in self.reaction_fonts if all(d.textlength(s, font=f) <= W - 4 * MARGIN for _, s, _ in final)), self.reaction_fonts[-1])

  def _reaction(self, d, overlay: DriverOverlay, t, y, reserve=False):
    """the reaction box; with reserve its space is kept even before anything is seen, so the rows below don't move"""
    f = self._reaction_font(d, overlay)
    step = int(f.size * 1.3)
    lines = overlay.reaction_lines(t)
    rows = max(len(overlay.reaction_lines(np.inf)), 1) if reserve else len(lines)
    if not rows:
      return y
    if lines:
      d.rounded_rectangle((MARGIN, y, W - MARGIN, y + len(lines) * step + MARGIN), radius=24, fill=BOX)
    ty = y + MARGIN // 2
    for _, s, color in lines:
      d.text((2 * MARGIN, ty), s, font=f, fill=color, anchor="lt")
      ty += step
    return y + rows * step + MARGIN

  def _reaction_grid(self, d, overlay: DriverOverlay, t, y):
    """SEEN | off gas over BRAKE | STOPPED, its space kept from the start so the rows below don't move"""
    cells = {'seen': (0, 0), 'gas_off': (0, 1), 'brake': (1, 0), 'stop': (1, 1)}
    final = overlay.reaction_lines(np.inf, short=True)
    if not final:
      return y
    cell_w = (W - 2 * MARGIN) // 2 - MARGIN
    f = next((f for f in self.reaction_fonts if all(d.textlength(s, font=f) <= cell_w for _, s, _ in final)), self.reaction_fonts[-1])
    step = int(f.size * 1.35)
    rows = 2 if any(cells[k][0] for k, _, _ in final) else 1
    lines = overlay.reaction_lines(t, short=True)
    if lines:
      d.rounded_rectangle((MARGIN, y, W - MARGIN, y + rows * step + MARGIN), radius=24, fill=BOX)
    for key, s, color in lines:
      row, col = cells[key]
      d.text((2 * MARGIN + col * (cell_w + MARGIN), y + MARGIN // 2 + row * step), s, font=f, fill=color, anchor="lt")
    return y + rows * step + MARGIN

  def _bar(self, d, x, y, w, h, frac, color, active):
    d.rectangle((x, y, x + w, y + h), fill=(45, 45, 50))
    if (fill_w := int(w * min(max(frac, 0.0), 1.0))) > 0:
      d.rectangle((x, y, x + fill_w, y + h), fill=color if active else tuple(c // 2 for c in color))

  def _panel(self, d, overlay: DriverOverlay, t, y):
    st = overlay.state(t, self.metric)
    x = MARGIN

    speed = f"{st['speed']:.0f}"
    d.text((x, y), speed, font=self.speed_font, fill=WHITE, anchor="lt")
    sw = d.textlength(speed, font=self.speed_font)
    base = y + 165
    d.text((x + sw + 20, base), st['unit'], font=self.label_font, fill=LIGHTGRAY, anchor="ls")
    d.text((W - MARGIN, base), f"{st['a']:+.1f} m/s²", font=self.label_font, fill=SALMON if st['a'] < -2 else LIGHTGRAY, anchor="rs")
    y += 205

    for label, frac, value, color, active in (('GAS', st['gas_frac'], st['gas_text'], GREEN, st['gas']),
                                              ('BRAKE', st['brake_frac'], st['brake_text'], RED, st['brake'])):
      d.text((x, y), label, font=self.label_font, fill=color if active else GRAY, anchor="lt")
      self._bar(d, x + 210, y + 6, W - 2 * MARGIN - 210 - 160, 50, frac, color, active)
      d.text((W - MARGIN, y), value, font=self.label_font, fill=WHITE if active else GRAY, anchor="rt")
      y += 82

    y += 10
    d.text((x, y), f"openpilot {'ENGAGED' if st['engaged'] else 'off'}", font=self.small_font, fill=BLUE if st['engaged'] else GRAY, anchor="lt")
    d.text((W - MARGIN, y), f"cruise {'on' if st['cruise'] else 'off'}", font=self.small_font, fill=WHITE if st['cruise'] else GRAY, anchor="rt")
    y += 78

    self._reaction(d, overlay, t, y)

  def _compact_panel(self, d, overlay: DriverOverlay, t, y):
    """reaction first, as a 2x2 grid, then speed and status on one row, then gas and brake side by side"""
    st = overlay.state(t, self.metric)
    x = MARGIN
    y = self._reaction_grid(d, overlay, t, y) + 16

    speed = f"{st['speed']:.0f}"
    d.text((x, y), speed, font=self.speed_font, fill=WHITE, anchor="lt")
    sw = d.textlength(speed, font=self.speed_font)
    d.text((x + sw + 16, y + 98), st['unit'], font=self.label_font, fill=LIGHTGRAY, anchor="ls")
    d.text((W - MARGIN, y + 8), f"{st['a']:+.1f} m/s²", font=self.label_font, fill=SALMON if st['a'] < -2 else LIGHTGRAY, anchor="rt")
    status = f"openpilot {'ENGAGED' if st['engaged'] else 'off'} · cruise {'on' if st['cruise'] else 'off'}"
    d.text((W - MARGIN, y + 98), status, font=self.small_font, fill=BLUE if st['engaged'] else GRAY, anchor="rs")
    y += 125

    half = (W - 3 * MARGIN) // 2
    for i, (label, frac, value, color, active) in enumerate((('GAS', st['gas_frac'], st['gas_text'], GREEN, st['gas']),
                                                             ('BRAKE', st['brake_frac'], st['brake_text'], RED, st['brake']))):
      bx = MARGIN + i * (half + MARGIN)
      d.text((bx, y), label, font=self.label_font, fill=color if active else GRAY, anchor="lt")
      d.text((bx + half, y), value, font=self.label_font, fill=WHITE if active else GRAY, anchor="rt")
      self._bar(d, bx, y + 58, half, 34, frac, color, active)


def make_vertical(video, story: Story, times, fps, cabin_files=None, cabin_start_frame=0):
  """lay the rendered clip out on story frames, replacing it. cabin_files: the clip's dcamera.hevc files in order, starting
  cabin_start_frame frames into the first"""
  tmp = f"{video}.vertical.mp4"
  inputs = ['-i', video, '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', f'{W}x{H}', '-r', str(fps), '-i', 'pipe:0']
  # videos on a plain background, then the story frame (clear over the videos) on top
  graph = f'color=c=0x{BG[0]:02x}{BG[1]:02x}{BG[2]:02x}:s={W}x{H}:r={fps}[bg];[0:v]scale={W}:{story.video_h}[v];[bg][v]overlay=0:{story.video_y}:shortest=1[s]'
  if cabin_files and story.cabin_y is not None:
    # raw hevc has no timestamps: number the frames at fps, cut the clip's frames, mirror it like the device does
    inputs += ['-f', 'hevc', '-r', str(fps), '-i', 'concat:' + '|'.join(cabin_files)]
    end_frame = cabin_start_frame + len(times)
    cabin = f'trim=start_frame={cabin_start_frame}:end_frame={end_frame},setpts=PTS-STARTPTS,hflip,crop=iw:iw*{CABIN_H}/{W},scale={W}:{CABIN_H}'
    graph += f';[2:v]{cabin}[c];[s][c]overlay=0:{story.cabin_y}[s2]'
    out = '[s2]'
  else:
    out = '[s]'
  graph += f';{out}[1:v]overlay=0:0:shortest=1,format=yuv420p[out]'
  cmd = [pcm_ffmpeg(), '-v', 'warning', '-y', *inputs, '-filter_complex', graph,
         '-map', '[out]', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-r', str(fps), tmp]
  proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
  assert proc.stdin is not None
  try:
    for t in times:
      proc.stdin.write(story.frame(t))
  finally:
    proc.stdin.close()
  if proc.wait() != 0:
    raise RuntimeError(f"ffmpeg failed laying out {video} vertically")
  os.replace(tmp, video)
