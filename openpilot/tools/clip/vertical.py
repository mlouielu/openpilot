"""A 1080x1920 story layout: clock on top, the rendered clip in the middle, the driver panel below, sized for a phone."""
import os
import subprocess
from importlib.resources import files

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from openpilot.tools.clip.driver_overlay import BLUE, GRAY, GREEN, LIGHTGRAY, RED, SALMON, WHITE, DriverOverlay
from openpilot.tools.replay.audio_player import pcm_ffmpeg

W, H = 1080, 1920
MARGIN = 48
SAFE_TOP = 220  # stories draw the progress bar and profile name above this, and the reply box over the bottom ~220 px
HEADER = 420
BG = (12, 12, 14)
FONT_DIR = files("openpilot.selfdrive").joinpath("assets", "fonts")


def font(name, size):
  return ImageFont.truetype(str(FONT_DIR.joinpath(name)), size)


class Story:
  def __init__(self, video_w, video_h, overlay=None, title=None, metric=False):
    self.video_h = int(round(W * video_h / video_w / 2)) * 2
    self.overlay, self.title, self.metric = overlay, title, metric
    self.clock_font = font("JetBrainsMono-Medium.ttf", 110)
    self.title_font = font("Inter-SemiBold.ttf", 52)
    self.speed_font = font("Inter-Bold.ttf", 190)
    self.label_font = font("Inter-SemiBold.ttf", 58)
    self.small_font = font("Inter-Medium.ttf", 50)
    self.reaction_fonts = [font("Inter-Bold.ttf", s) for s in (56, 50, 44, 38)]

  @property
  def video_y(self):
    return HEADER

  def frame(self, t) -> bytes:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)

    y = SAFE_TOP
    if self.title:
      d.text((W // 2, y), self.title, font=self.title_font, fill=WHITE, anchor="mt")
      y += 70
    ms = round(t * 1000)
    d.text((W // 2, HEADER - 24), f"{ms // 60000:02d}:{ms % 60000 / 1000:06.3f}", font=self.clock_font, fill=WHITE, anchor="mb")

    if self.overlay is not None:
      self._panel(d, self.overlay, t, HEADER + self.video_h + 30)
    return img.tobytes()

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
      bx, bw, bh = x + 210, W - 2 * MARGIN - 210 - 160, 50
      d.rectangle((bx, y + 6, bx + bw, y + 6 + bh), fill=(45, 45, 50))
      fill = color if active else tuple(c // 2 for c in color)
      if (fill_w := int(bw * min(max(frac, 0.0), 1.0))) > 0:
        d.rectangle((bx, y + 6, bx + fill_w, y + 6 + bh), fill=fill)
      d.text((W - MARGIN, y), value, font=self.label_font, fill=WHITE if active else GRAY, anchor="rt")
      y += 82

    y += 10
    d.text((x, y), f"openpilot {'ENGAGED' if st['engaged'] else 'off'}", font=self.small_font, fill=BLUE if st['engaged'] else GRAY, anchor="lt")
    d.text((W - MARGIN, y), f"cruise {'on' if st['cruise'] else 'off'}", font=self.small_font, fill=WHITE if st['cruise'] else GRAY, anchor="rt")
    y += 78

    lines = overlay.reaction_lines(t)
    if lines:
      # the largest size that fits every line, so it doesn't jump as lines appear
      f = next((f for f in self.reaction_fonts if all(d.textlength(s, font=f) <= W - 4 * MARGIN for s, _ in overlay.reaction_lines(np.inf))),
               self.reaction_fonts[-1])
      step = int(f.size * 1.3)
      d.rounded_rectangle((MARGIN, y, W - MARGIN, y + len(lines) * step + MARGIN), radius=24, fill=(30, 30, 34))
      y += MARGIN // 2
      for s, color in lines:
        d.text((2 * MARGIN, y), s, font=f, fill=color, anchor="lt")
        y += step


def make_vertical(video, story: Story, times, fps):
  """lay the rendered clip out on story frames, replacing it"""
  tmp = f"{video}.vertical.mp4"
  cmd = [pcm_ffmpeg(), '-v', 'warning', '-y', '-i', video,
         '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(fps), '-i', 'pipe:0',
         '-filter_complex', f'[0:v]scale={W}:{story.video_h}[v];[1:v][v]overlay=0:{story.video_y}:shortest=1,format=yuv420p[out]',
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
