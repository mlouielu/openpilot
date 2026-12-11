#!/usr/bin/env python3
"""Play a route's local audio.ts files in sync with a running replay.

loggerd writes audio.ts (RecordAudio + RecordAudioLocalOnly) with timestamps on the logMonoTime clock,
so the replay position is taken from the logMonoTime of the carState messages replay publishes.
"""
import argparse
import bisect
import functools
import json
import shutil
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

from openpilot.cereal import messaging

PTS_WRAP = 2**33 / 90000  # mpegts timestamps are 33 bits at 90 kHz
SPEEDS = (0.2, 0.5, 1.0, 2.0, 4.0, 8.0)  # replay's playback speeds
STALE = 0.25  # s without messages before treating replay as paused
MAX_DRIFT = 0.15  # s between audio and replay before jumping the audio
CACHE = 3  # decoded segments kept in memory


def find_audio(paths):
  files = []
  for p in map(Path, paths):
    if p.is_dir():
      files += p.rglob('audio.ts')
    elif p.is_file():
      files.append(p)
    elif segments := sorted(d for d in p.parent.glob(f'{p.name}--*') if d.is_dir()):
      files += (f for d in segments for f in d.rglob('audio.ts'))  # <dir>/<route> for the <route>--<n> folders
    else:
      raise FileNotFoundError(p)
  return files


def probe(path):
  out = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'a:0', '-show_entries', 'stream=start_time,sample_rate',
                                 '-of', 'json', str(path)])
  streams = json.loads(out)['streams']
  if not streams or streams[0].get('start_time') in (None, 'N/A'):
    return None
  return float(streams[0]['start_time']), int(streams[0]['sample_rate'])


@functools.cache
def pcm_ffmpeg():
  # the ffmpeg bundled with openpilot's venv has no raw PCM output, so fall back to a system one
  for candidate in dict.fromkeys(filter(None, [shutil.which('ffmpeg'), '/usr/bin/ffmpeg', '/usr/local/bin/ffmpeg', '/opt/homebrew/bin/ffmpeg'])):
    try:
      muxers = subprocess.run([candidate, '-hide_banner', '-muxers'], capture_output=True, text=True).stdout
    except OSError:
      continue
    if any(line.split()[1:2] == ['f32le'] for line in muxers.splitlines()):
      return candidate
  raise RuntimeError('no ffmpeg with raw PCM output found; install ffmpeg from your package manager')


def decode(path, rate):
  pcm = subprocess.check_output([pcm_ffmpeg(), '-v', 'error', '-i', str(path), '-ac', '1', '-ar', str(rate), '-f', 'f32le', '-'])
  return np.frombuffer(pcm, dtype=np.float32)


class AudioPlayer:
  def __init__(self, paths, offset=0.0, volume=1.0, service='carState'):
    segments = []
    for f in find_audio(paths):
      info = probe(f)
      if info is None:
        print(f'skipping {f}: no audio stream')
      else:
        segments.append((info[0], info[1], f))
    if not segments:
      raise ValueError(f'no audio.ts found in {", ".join(map(str, paths))}')
    segments.sort()
    self.starts = [s[0] for s in segments]
    self.files = [s[2] for s in segments]
    self.rate = segments[0][1]
    self.offset = offset
    self.volume = volume  # gain, 1.0 = as recorded
    self.service = service

    self.cache = {}  # segment index -> samples
    self.loading = set()
    self.lock = threading.Lock()
    self.cursor = 0.0  # audio time in s, on the wrapped pts clock
    self.speed = 1.0
    self.playing = False

    self.sm = messaging.SubMaster([service])
    self.anchor = None  # (logMonoTime s, wall time) of the latest message
    self.history = deque()  # (wall, mono) over the last second, for the speed estimate
    self.stream = None

  def start(self):
    import sounddevice as sd
    # output devices often can't open the 16 kHz the mic records at, so decode straight to the device's rate
    recorded = self.rate
    self.rate = int(sd.query_devices(kind='output')['default_samplerate'])
    self.stream = sd.OutputStream(samplerate=self.rate, channels=1, dtype='float32', callback=self._callback)
    self.stream.start()
    print(f'playing {len(self.files)} audio.ts files, recorded at {recorded} Hz, output at {self.rate} Hz')

  def stop(self):
    if self.stream is not None:
      self.stream.close()

  def _segment(self, t):
    i = bisect.bisect_right(self.starts, t) - 1
    return i if i >= 0 else None

  def _load(self, i):
    try:
      samples = decode(self.files[i], self.rate)
    except subprocess.CalledProcessError as e:
      print(f'failed to decode {self.files[i]}: {e}')
      samples = np.zeros(0, dtype=np.float32)
    with self.lock:
      self.cache[i] = samples
      self.loading.discard(i)
      for k in sorted(self.cache, key=lambda k: abs(k - i))[CACHE:]:
        del self.cache[k]

  def _request(self, i):
    if i is None or i >= len(self.files) or i in self.cache or i in self.loading:
      return
    self.loading.add(i)
    threading.Thread(target=self._load, args=(i,), daemon=True).start()

  def _samples(self, times):
    out = np.zeros(len(times), dtype=np.float32)
    i = self._segment(times[0])
    for j in (i, None if i is None else i + 1):  # a block can straddle two segments
      samples = self.cache.get(j) if j is not None else None
      if samples is None or len(samples) == 0:
        continue
      pos = (times - self.starts[j]) * self.rate
      mask = (pos >= 0) & (pos < len(samples) - 1)
      idx = pos[mask].astype(np.int64)
      frac = (pos[mask] - idx).astype(np.float32)
      out[mask] = samples[idx] * (1 - frac) + samples[idx + 1] * frac
    return out

  def _callback(self, outdata, frames, _time, _status):
    with self.lock:
      if not self.playing:
        outdata.fill(0)
        return
      times = self.cursor + np.arange(frames) * self.speed / self.rate
      self.cursor += frames * self.speed / self.rate
      outdata[:, 0] = np.clip(self._samples(times) * self.volume, -1.0, 1.0)

  def update(self):
    """Follow replay; call this regularly (every frame or every ~20 ms)."""
    self.sm.update(0)
    now = time.monotonic()
    if self.sm.updated[self.service]:
      mono = self.sm.logMonoTime[self.service] / 1e9
      if self.history and not (0 <= mono - self.history[-1][1] < 0.5 + 8 * (now - self.history[-1][0])):
        self.history.clear()  # seek
      self.history.append((now, mono))
      while now - self.history[0][0] > 1.0:
        self.history.popleft()
      self.anchor = (mono, now)

    if self.anchor is None or now - self.anchor[1] > STALE:
      self.playing = False
      return

    if len(self.history) > 1 and self.history[-1][0] - self.history[0][0] > 0.3:
      (w0, m0), (w1, m1) = self.history[0], self.history[-1]
      rate = (m1 - m0) / (w1 - w0)
      nearest = min(SPEEDS, key=lambda s: abs(s - rate))
      if abs(nearest - rate) < 0.15 * nearest:
        self.speed = nearest

    target = (self.anchor[0] + (now - self.anchor[1]) * self.speed + self.offset) % PTS_WRAP
    i = self._segment(target)
    self._request(i)
    self._request(None if i is None else i + 1)
    with self.lock:
      if not self.playing or abs(self.cursor - target) > MAX_DRIFT * max(1.0, self.speed):
        self.cursor = target
      self.playing = True


def main():
  parser = argparse.ArgumentParser(description='Play audio.ts files in sync with a running replay.')
  parser.add_argument('paths', nargs='+', help='route or segment directories, or audio.ts files')
  parser.add_argument('--offset', type=float, default=0.0, help='shift the audio by this many seconds (positive = later in the recording)')
  parser.add_argument('--volume', type=float, default=1.0, help='gain, 1.0 plays as recorded, 2.0 twice as loud')
  args = parser.parse_args()

  player = AudioPlayer(args.paths, args.offset, args.volume)
  player.start()
  try:
    while True:
      player.update()
      time.sleep(0.02)
  except KeyboardInterrupt:
    pass
  finally:
    player.stop()


if __name__ == '__main__':
  main()
