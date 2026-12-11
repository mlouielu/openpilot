"""Cut a clip's window out of the route's audio.ts files and mux it into the rendered video.

audio.ts timestamps are logMonoTime, and clip times start at each segment's first road camera frame, so each segment's
first frame time from its log places its audio on the clip's timeline.
"""
import logging
import os
import subprocess

import numpy as np

from openpilot.tools.clip.driver_overlay import segment_start
from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.replay.audio_player import PTS_WRAP, decode, pcm_ffmpeg, probe

RATE = 48000
logger = logging.getLogger('clip')


def clip_audio(audio_paths, log_paths, first_segment, start, end, offset=0.0):
  """mono float32 samples at RATE for route times start..end, silent where there's no audio; None if there's none at all"""
  out = np.zeros(int(round((end - start) * RATE)), dtype=np.float32)
  found = False
  for seg, (audio, log) in enumerate(zip(audio_paths, log_paths, strict=True), start=first_segment):
    if audio is None or log is None:
      continue
    info = probe(audio)
    if info is None:
      continue
    t0 = segment_start(list(LogReader(log))) / 1e9
    delta = (info[0] - t0) % PTS_WRAP  # audio pts are 33 bit at 90 kHz and wrap
    if delta > PTS_WRAP / 2:
      delta -= PTS_WRAP
    samples = decode(audio, RATE)
    first = int(round((seg * 60 + delta - offset - start) * RATE))  # index into out of the segment's first sample
    lo, hi = max(first, 0), min(first + len(samples), len(out))
    if lo < hi:
      out[lo:hi] = samples[lo - first:hi - first]
      found = True
  return out if found else None


def mux_audio(video, samples):
  tmp = f"{video}.audio.mp4"
  cmd = [pcm_ffmpeg(), '-v', 'warning', '-y', '-i', video, '-f', 'f32le', '-ar', str(RATE), '-ac', '1', '-i', 'pipe:0',
         '-map', '0:v', '-map', '1:a', '-c:v', 'copy', '-c:a', 'aac', '-b:a', '96k', '-shortest', tmp]
  subprocess.run(cmd, input=samples.astype(np.float32).tobytes(), check=True)
  os.replace(tmp, video)
