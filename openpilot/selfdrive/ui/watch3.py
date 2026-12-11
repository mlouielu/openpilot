#!/usr/bin/env python3
import argparse
import raylib_nb as rl

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.onroad.cameraview import CameraView, color_curve


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description="Show the road, wide road and cabin cameras together.")
  parser.add_argument("--audio", nargs="+", metavar="PATH", help="play audio.ts files from these route or segment directories in sync with replay")
  parser.add_argument("--audio-offset", type=float, default=0.0, help="shift the audio by this many seconds")
  parser.add_argument("--audio-volume", type=float, default=1.0, help="audio gain, 1.0 plays as recorded; up/down arrows change it")
  parser.add_argument("--gamma", type=float, default=1.0, help="display gamma; 1.0 shows the video as encoded, 1.28 brightens it like the device's screen")
  args = parser.parse_args()

  frame_color = (color_curve(lambda c: c ** (1 / args.gamma)), 1.0)
  CameraView._frame_color = lambda self: frame_color

  player = None
  if args.audio:
    from openpilot.tools.replay.audio_player import AudioPlayer
    player = AudioPlayer(args.audio, args.audio_offset, args.audio_volume)
    player.start()

  gui_app.init_window("watch3")
  road = CameraView("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD)
  driver = CameraView("camerad", VisionStreamType.VISION_STREAM_CABIN)
  wide = CameraView("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD)
  for _ in gui_app.render():
    if player is not None:
      player.update()
      key = rl.get_key_pressed()
      if key in (rl.KEY_UP, rl.KEY_DOWN):
        player.volume = min(max(player.volume * (1.25 if key == rl.KEY_UP else 0.8), 0.05), 20.0)
        print(f"audio volume {player.volume:.2f}x")
    road.render(rl.Rectangle(gui_app.width // 4, 0, gui_app.width // 2, gui_app.height // 2))
    driver.render(rl.Rectangle(0, gui_app.height // 2, gui_app.width // 2, gui_app.height // 2))
    wide.render(rl.Rectangle(gui_app.width // 2, gui_app.height // 2, gui_app.width // 2, gui_app.height // 2))
