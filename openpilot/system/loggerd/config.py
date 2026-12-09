import os
from openpilot.common.hardware.hw import Paths


CAMERA_FPS = 20
SEGMENT_LENGTH = 60

def is_cabin_file(fn: str) -> bool:
  return os.path.basename(fn).startswith("dcamera")

# kept on the device, never uploaded
LOCAL_ONLY_FILES = ("audio.ts",)

def is_local_only_file(fn: str) -> bool:
  return os.path.basename(fn) in LOCAL_ONLY_FILES

def get_available_percent(default: float) -> float:
  try:
    statvfs = os.statvfs(Paths.log_root())
    available_percent = 100.0 * statvfs.f_bavail / statvfs.f_blocks
  except OSError:
    available_percent = default

  return available_percent


def get_available_bytes(default: int) -> int:
  try:
    statvfs = os.statvfs(Paths.log_root())
    available_bytes = statvfs.f_bavail * statvfs.f_frsize
  except OSError:
    available_bytes = default

  return available_bytes
