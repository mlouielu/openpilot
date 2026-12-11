#!/usr/bin/env python3
import math
import os
import sys
import time
import logging
import subprocess
import threading
import queue
import multiprocessing
import itertools
import numpy as np
import tqdm
from argparse import ArgumentParser, ArgumentTypeError
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace
from concurrent.futures import ThreadPoolExecutor, as_completed

from openpilot.tools.lib.route import FileName, Route
from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.lib.filereader import FileReader
from openpilot.tools.lib.framereader import FrameReader, ffprobe
from openpilot.selfdrive.test.process_replay.migration import migrate_all
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.utils import Timer
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcServer

FRAMERATE = 20
DEMO_ROUTE, DEMO_START, DEMO_END = '5beb9b58bd12b691/0000010a--a51155e496', 90, 105

logger = logging.getLogger('clip')


def route_time(s: str) -> float:
  """seconds, or [hh:]mm:ss[.fff] as the time overlay shows it"""
  try:
    t = 0.0
    for part in s.split(":"):
      t = t * 60 + float(part)
    return t
  except ValueError:
    raise ArgumentTypeError(f"invalid time {s!r}, use seconds or mm:ss.fff") from None


def parse_args():
  parser = ArgumentParser(description="Direct clip renderer")
  parser.add_argument("route", nargs="?", help="Route ID (dongle/route or dongle/route/start/end)")
  parser.add_argument("-s", "--start", type=lambda s: int(route_time(s)), help="Start time, seconds or mm:ss")
  parser.add_argument("-e", "--end", type=lambda s: math.ceil(route_time(s)), help="End time, seconds or mm:ss")
  parser.add_argument("-o", "--output", default="output.mp4", help="Output file path")
  parser.add_argument("-d", "--data-dir", help="Local directory with route data")
  parser.add_argument("-t", "--title", help="Title overlay text")
  parser.add_argument("-f", "--file-size", type=float, default=9.0, help="Target file size in MB")
  parser.add_argument("-x", "--speed", type=int, default=1, help="Speed multiplier")
  parser.add_argument("--demo", action="store_true", help="Use demo route with default timing")
  parser.add_argument("--big", action="store_true", help="Use big UI (2160x1080)")
  parser.add_argument("--qcam", action="store_true", help="Use qcamera instead of fcamera")
  parser.add_argument("--windowed", action="store_true", help="Show window")
  parser.add_argument("--no-metadata", action="store_true", help="Disable metadata overlay")
  parser.add_argument("--no-time-overlay", action="store_true", help="Disable time overlay")
  parser.add_argument("--driver", action="store_true", help="Show speed, gas, brake and engagement")
  parser.add_argument("--seen", type=route_time, help="When something was first seen, seconds or mm:ss.fff; shows the reaction time (implies --driver)")
  parser.add_argument("--no-audio", action="store_true", help="Leave out the audio from local audio.ts files")
  parser.add_argument("--vertical", action="store_true", help="1080x1920 for phone stories: clock on top, the clip in the middle, driver panel below")
  parser.add_argument("--cabin", action="store_true", help="Stack the cabin camera under the clip (implies --vertical)")
  parser.add_argument("--audio-offset", type=float, default=0.0, help="Shift the audio by this many seconds")
  parser.add_argument("--audio-gain", type=float, default=1.0, help="Audio volume, 1 as recorded, 4 four times louder")
  args = parser.parse_args()
  args.driver = args.driver or args.seen is not None
  args.vertical = args.vertical or args.cabin

  if args.demo:
    args.route, args.start, args.end = args.route or DEMO_ROUTE, args.start or DEMO_START, args.end or DEMO_END
  elif not args.route:
    parser.error("route is required (or use --demo)")

  if args.route and args.route.count('/') == 3:
    parts = args.route.split('/')
    args.route, args.start, args.end = '/'.join(parts[:2]), args.start or int(parts[2]), args.end or int(parts[3])

  if args.start is None or args.end is None:
    parser.error("--start and --end are required")
  if args.end <= args.start:
    parser.error(f"end ({args.end}) must be greater than start ({args.start})")
  if args.seen is not None and not args.start <= args.seen < args.end:
    parser.error(f"--seen ({args.seen}) must be inside the clip ({args.start}-{args.end})")
  return args


class LocalRoute:
  """a route in the device's layout, <data_dir>/<route>--<n>/, which needs no dongle id"""
  def __init__(self, name, data_dir):
    segments = {}
    for d in Path(data_dir).glob(f"{name}--*"):
      if d.is_dir() and d.name[len(name) + 2:].isdigit():
        segments[int(d.name[len(name) + 2:])] = d
    if not segments:
      raise FileNotFoundError(f"no {name}--<n> segment folders in {data_dir}")
    self._paths = [segments.get(i) for i in range(max(segments) + 1)]
    self.name = SimpleNamespace(canonical_name=name)

  def _files(self, names):
    return [next((str(d / n) for n in names if d is not None and (d / n).is_file()), None) for d in self._paths]

  def log_paths(self):
    return self._files(FileName.RLOG + ('rlog',))

  def camera_paths(self):
    return self._files(FileName.FCAMERA)

  def ecamera_paths(self):
    return self._files(FileName.ECAMERA)

  def dcamera_paths(self):
    return self._files(FileName.DCAMERA)

  def qcamera_paths(self):
    return self._files(FileName.QCAMERA)

  def audio_paths(self):
    return self._files(('audio.ts',))  # RecordAudioLocalOnly, never uploaded


def load_route(name, data_dir):
  if data_dir and "|" not in name and "/" not in name:
    return LocalRoute(name, data_dir)
  return Route(name, data_dir=data_dir)


def setup_env(output_path: str, big: bool = False, speed: int = 1, target_mb: float = 0, duration: int = 0, headless: bool = True):
  os.environ.update({"RECORD": "1", "RECORD_OUTPUT": str(Path(output_path).with_suffix(".mp4"))})
  # record at the UI's own size; auto scaling also opens a probe window first, which crashes the next init_window on some desktops
  os.environ.setdefault("SCALE", "1")
  if headless:
    os.environ["OFFSCREEN"] = "1"
  if speed > 1:
    os.environ["RECORD_SPEED"] = str(speed)
  if target_mb > 0 and duration > 0:
    os.environ["RECORD_BITRATE"] = f"{int(target_mb * 8 * 1024 / (duration / speed))}k"
  if big:
    os.environ["BIG"] = "1"


def _download_segment(path: str) -> bytes:
  with FileReader(path) as f:
    return bytes(f.read())


def _parse_and_chunk_segment(args: tuple) -> list[dict]:
  raw_data, fps = args
  from openpilot.tools.lib.logreader import _LogFileReader
  messages = migrate_all(list(_LogFileReader("", dat=raw_data, sort_by_time=True)))
  if not messages:
    return []

  dt_ns, chunks, current, next_time = 1e9 / fps, [], {}, messages[0].logMonoTime + 1e9 / fps
  for msg in messages:
    if msg.logMonoTime >= next_time:
      chunks.append(current)
      current, next_time = {}, next_time + dt_ns * ((msg.logMonoTime - next_time) // dt_ns + 1)
    current[msg.which()] = msg
  return chunks + [current] if current else chunks


def load_logs_parallel(log_paths: list[str], fps: int = 20) -> list[dict]:
  num_workers = min(16, len(log_paths), (multiprocessing.cpu_count() or 1))
  logger.info(f"Downloading {len(log_paths)} segments with {num_workers} workers...")

  with ThreadPoolExecutor(max_workers=num_workers) as pool:
    futures = {pool.submit(_download_segment, path): idx for idx, path in enumerate(log_paths)}
    raw_data = {futures[f]: f.result() for f in as_completed(futures)}

  logger.info("Parsing and chunking segments...")
  with multiprocessing.Pool(num_workers) as pool:
    return list(itertools.chain.from_iterable(pool.map(_parse_and_chunk_segment, [(raw_data[i], fps) for i in range(len(log_paths))])))


def patch_submaster(message_chunks, ui_state):
  # Reset started_frame so alerts render correctly (recv_frame must be >= started_frame)
  ui_state._started_frame = 0
  ui_state.started_time = time.monotonic()

  def mock_update(timeout=None):
    sm, t = ui_state.sm, time.monotonic()
    sm.updated = dict.fromkeys(sm.services, False)
    if sm.frame < len(message_chunks):
      for svc, msg in message_chunks[sm.frame].items():
        if svc in sm.data:
          sm.seen[svc] = sm.updated[svc] = sm.alive[svc] = sm.valid[svc] = True
          sm.data[svc] = getattr(msg.as_builder(), svc)
          sm.logMonoTime[svc], sm.recv_time[svc], sm.recv_frame[svc] = msg.logMonoTime, t, sm.frame
    sm.frame += 1
  ui_state.sm.update = mock_update


def get_frame_dimensions(camera_path: str) -> tuple[int, int]:
  """Get frame dimensions from a video file using ffprobe."""
  probe = ffprobe(camera_path)
  stream = probe["streams"][0]
  return stream["width"], stream["height"]


def iter_segment_frames(camera_paths, start_time, end_time, fps=20, use_qcam=False, frame_size: tuple[int, int] | None = None):
  frames_per_seg = fps * 60
  start_frame, end_frame = int(start_time * fps), int(end_time * fps)
  current_seg: int = -1
  get_frame: Callable[[int], np.ndarray] | None = None

  for global_idx in range(start_frame, end_frame):
    seg_idx, local_idx = global_idx // frames_per_seg, global_idx % frames_per_seg

    if seg_idx != current_seg:
      current_seg = seg_idx
      path = camera_paths[seg_idx] if seg_idx < len(camera_paths) else None
      if not path:
        raise RuntimeError(f"No camera file for segment {seg_idx}")

      if use_qcam:
        w, h = frame_size or get_frame_dimensions(path)
        with FileReader(path) as f:
          result = subprocess.run(["ffmpeg", "-v", "quiet", "-i", "pipe:0", "-map", "0:v:0", "-f", "rawvideo", "-pix_fmt", "nv12", "pipe:1"],
                                  input=f.read(), capture_output=True)
        if result.returncode != 0:
          raise RuntimeError(f"ffmpeg failed: {result.stderr.decode()}")
        seg_frames = np.frombuffer(result.stdout, dtype=np.uint8).reshape(-1, w * h * 3 // 2)
        get_frame = seg_frames.__getitem__
      else:
        get_frame = FrameReader(path, pix_fmt="nv12").get

    assert get_frame is not None
    yield global_idx, get_frame(local_idx)


def video_size(path: str) -> tuple[int, int]:
  """of a whole file: an mp4 keeps its stream info at the end, past what get_frame_dimensions reads"""
  out = subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height", "-of", "csv=p=0", path])
  w, h = out.decode().strip().split(",")
  return int(w), int(h)


class FrameQueue:
  def __init__(self, camera_paths, start_time, end_time, fps=20, prefetch_count=60, use_qcam=False):
    # Probe first valid camera file for dimensions
    first_path = next((p for p in camera_paths if p), None)
    if not first_path:
      raise RuntimeError("No valid camera paths")
    self.frame_w, self.frame_h = get_frame_dimensions(first_path)

    self._queue, self._stop, self._error = queue.Queue(maxsize=prefetch_count), threading.Event(), None
    self._thread = threading.Thread(target=self._worker,
                                    args=(camera_paths, start_time, end_time, fps, use_qcam, (self.frame_w, self.frame_h)), daemon=True)
    self._thread.start()

  def _worker(self, camera_paths, start_time, end_time, fps, use_qcam, frame_size):
    try:
      for idx, data in iter_segment_frames(camera_paths, start_time, end_time, fps, use_qcam, frame_size):
        if self._stop.is_set():
          break
        self._queue.put((idx, data.tobytes()))
    except Exception as e:
      logger.exception("Decode error")
      self._error = e
    finally:
      self._queue.put(None)

  def get(self, timeout=60.0):
    if self._error:
      raise self._error
    result = self._queue.get(timeout=timeout)
    if result is None:
      raise StopIteration("No more frames")
    return result

  def stop(self):
    self._stop.set()
    while not self._queue.empty():
      try:
        self._queue.get_nowait()
      except queue.Empty:
        break
    self._thread.join(timeout=2.0)


def load_route_metadata(route):
  from openpilot.common.params import Params, UnknownKeyName
  path = next((item for item in route.log_paths() if item), None)
  if not path:
    raise Exception('error getting route metadata: cannot find any uploaded logs')
  lr = LogReader(path)
  init_data, car_params = lr.first('initData'), lr.first('carParams')

  params = Params()
  for entry in init_data.params.entries:
    try:
      params.put(entry.key, params.cpp2python(entry.key, entry.value), block=True)
    except UnknownKeyName:
      pass

  origin = init_data.gitRemote.split('/')[3] if len(init_data.gitRemote.split('/')) > 3 else 'unknown'
  return {
    'version': init_data.version, 'route': route.name.canonical_name,
    'car': car_params.carFingerprint if car_params else 'unknown', 'origin': origin,
    'branch': init_data.gitBranch, 'commit': init_data.gitCommit[:7], 'modified': str(init_data.dirty).lower(),
  }


def draw_text_box(text, x, y, size, gui_app, font, color=None, center=False):
  import raylib_nb as rl
  from openpilot.system.ui.lib.text_measure import measure_text_cached
  box_color, text_color = rl.Color(0, 0, 0, 85), color or rl.WHITE
  text_size = measure_text_cached(font, text, size)
  text_width, text_height = int(text_size.x), int(text_size.y)
  if center:
    x = (gui_app.width - text_width) // 2
  rl.draw_rectangle(x - 8, y - 4, text_width + 16, text_height + 8, box_color)
  rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, text_color)


def render_overlays(gui_app, font, big, metadata, title, start_time, frame_idx, show_metadata, show_time):
  from openpilot.system.ui.lib.text_measure import measure_text_cached
  from openpilot.system.ui.lib.wrap_text import wrap_text
  metadata_size = 16 if big else 12
  title_size = 32 if big else 24
  time_size = 24 if big else 16

  # Time overlay
  time_width = 0
  if show_time:
    t = start_time + frame_idx / FRAMERATE
    ms = round(t * 1000)
    time_text = f"{ms // 60000:02d}:{ms % 60000 / 1000:06.3f}"
    time_width = int(measure_text_cached(font, time_text, time_size).x)
    draw_text_box(time_text, gui_app.width - time_width - 5, 0, time_size, gui_app, font)

  # Metadata overlay (first 5 seconds)
  if show_metadata and metadata and frame_idx < FRAMERATE * 5:
    m = metadata
    text = ", ".join([f"openpilot v{m['version']}", f"route: {m['route']}", f"car: {m['car']}", f"origin: {m['origin']}",
                      f"branch: {m['branch']}", f"commit: {m['commit']}", f"modified: {m['modified']}"])
    # Wrap text if too wide (leave margin on each side)
    margin = 2 * (time_width + 10 if show_time else 20)  # leave enough margin for time overlay
    max_width = gui_app.width - margin
    lines = wrap_text(font, text, metadata_size, max_width)

    # Draw wrapped metadata text
    y_offset = 6
    for line in lines:
      draw_text_box(line, 0, y_offset, metadata_size, gui_app, font, center=True)
      line_height = int(measure_text_cached(font, line, metadata_size).y) + 4
      y_offset += line_height

  # Title overlay
  if title:
    draw_text_box(title, 0, 60, title_size, gui_app, font, center=True)


def clip(route: Route | LocalRoute, output: str, start: int, end: int, headless: bool = True, big: bool = False,
         title: str | None = None, show_metadata: bool = True, show_time: bool = True, use_qcam: bool = False,
         driver: bool = False, seen: float | None = None, audio: bool = True, audio_offset: float = 0.0, vertical: bool = False, audio_gain: float = 1.0,
         cabin: bool = False):
  timer, duration = Timer(), end - start

  import raylib_nb as rl
  if big:
    from openpilot.selfdrive.ui.onroad.augmented_road_view import AugmentedRoadView
  else:
    from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, FontWeight
  timer.lap("import")

  logger.info(f"Clipping {route.name.canonical_name}, {start}s-{end}s ({duration}s)")
  seg_start, seg_end = start // 60, (end - 1) // 60 + 1
  all_chunks = load_logs_parallel(route.log_paths()[seg_start:seg_end], fps=FRAMERATE)
  timer.lap("logs")

  frame_start = (start - seg_start * 60) * FRAMERATE
  message_chunks = all_chunks[frame_start:frame_start + duration * FRAMERATE]
  if not message_chunks:
    logger.error("No messages to render")
    sys.exit(1)

  driver_overlay = None
  if driver:
    from openpilot.tools.clip.driver_overlay import DriverOverlay, describe, load_driver_data
    driver_overlay = DriverOverlay(load_driver_data(route.log_paths()[seg_start:seg_end], seg_start), seen)
    timer.lap("driver")

  if headless:
    rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)

  with OpenpilotPrefix(shared_download_cache=True):
    metadata = load_route_metadata(route) if show_metadata else None
    camera_paths = route.qcamera_paths() if use_qcam else route.camera_paths()
    frame_queue = FrameQueue(camera_paths, start, end, fps=FRAMERATE, use_qcam=use_qcam)

    ecamera_paths = route.ecamera_paths() if not use_qcam else []
    wide_frame_queue: FrameQueue | None = None
    if any(p for p in ecamera_paths[seg_start:seg_end] if p):
      wide_frame_queue = FrameQueue(ecamera_paths, start, end, fps=FRAMERATE)

    vipc = VisionIpcServer("camerad")
    vipc.create_buffers(VisionStreamType.VISION_STREAM_NARROW_ROAD, 4, frame_queue.frame_w, frame_queue.frame_h)
    if wide_frame_queue:
      vipc.create_buffers(VisionStreamType.VISION_STREAM_WIDE_ROAD, 4, wide_frame_queue.frame_w, wide_frame_queue.frame_h)
    vipc.start_listener()

    patch_submaster(message_chunks, ui_state)
    gui_app.init_window("clip", fps=FRAMERATE)

    road_view = AugmentedRoadView()
    road_view.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
    font = gui_app.font(FontWeight.NORMAL)
    timer.lap("setup")

    frame_idx = 0
    with tqdm.tqdm(total=len(message_chunks), desc="Rendering", unit="frame") as pbar:
      for should_render, _, _ in gui_app.render():
        if frame_idx >= len(message_chunks):
          break
        _, frame_bytes = frame_queue.get()
        vipc.send(VisionStreamType.VISION_STREAM_NARROW_ROAD, frame_bytes, frame_idx, int(frame_idx * 5e7), int(frame_idx * 5e7))
        if wide_frame_queue:
          _, wide_bytes = wide_frame_queue.get()
          vipc.send(VisionStreamType.VISION_STREAM_WIDE_ROAD, wide_bytes, frame_idx, int(frame_idx * 5e7), int(frame_idx * 5e7))
        ui_state.update()
        if should_render:
          road_view.render()
          # vertical puts the title, clock and driver panel around the video instead
          render_overlays(gui_app, font, big, metadata, None if vertical else title, start, frame_idx, show_metadata, show_time and not vertical)
          if driver_overlay and not vertical:
            driver_overlay.render(gui_app, font, start + frame_idx / FRAMERATE, ui_state.is_metric)
        frame_idx += 1
        pbar.update(1)
    timer.lap("render")

    frame_queue.stop()
    if wide_frame_queue:
      wide_frame_queue.stop()
    gui_app.close()
    timer.lap("ffmpeg")

  if vertical:
    from openpilot.tools.clip.vertical import Story, make_vertical
    w, h = video_size(os.environ["RECORD_OUTPUT"])
    cabin_files = route.dcamera_paths()[seg_start:seg_end] if cabin else []
    if cabin and not all(cabin_files):
      logger.warning("No dcamera.hevc for every segment of the clip, leaving the cabin camera out")
      cabin_files = []
    story = Story(w, h, driver_overlay, title, ui_state.is_metric, cabin=bool(cabin_files))
    make_vertical(os.environ["RECORD_OUTPUT"], story, [start + i / FRAMERATE for i in range(len(message_chunks))], FRAMERATE,
                  cabin_files, (start - seg_start * 60) * FRAMERATE)
    timer.lap("vertical")

  if audio and isinstance(route, LocalRoute):
    from openpilot.tools.clip.audio import clip_audio, mux_audio
    samples = clip_audio(route.audio_paths()[seg_start:seg_end], route.log_paths()[seg_start:seg_end], seg_start, start, end, audio_offset)
    if samples is None:
      logger.info("No audio.ts for this clip, leaving it silent")
    else:
      mux_audio(os.environ["RECORD_OUTPUT"], np.clip(samples * audio_gain, -1.0, 1.0))
      timer.lap("audio")

  if driver_overlay and driver_overlay.reaction is not None:
    for line in describe(driver_overlay.reaction, ui_state.is_metric):
      logger.info(line)
  logger.info(f"Clip saved to: {Path(output).resolve()}")
  logger.info(f"Generated {timer.fmt(duration)}")


def main():
  logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s\t%(message)s")
  args = parse_args()

  headless = not args.windowed
  setup_env(args.output, big=args.big, speed=args.speed, target_mb=args.file_size, duration=args.end - args.start, headless=headless)
  clip(load_route(args.route, args.data_dir), args.output, args.start, args.end, headless,
       args.big, args.title, not args.no_metadata, not args.no_time_overlay, args.qcam, args.driver, args.seen,
       not args.no_audio and args.speed == 1, args.audio_offset, args.vertical, args.audio_gain, args.cabin)


if __name__ == "__main__":
  main()
