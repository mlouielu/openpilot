"""The CAN frame pandad lines its polls of the panda up with (selfdrive/pandad/can_align.h), for a car port that must
answer a frame within a few milliseconds of it arriving."""
from collections.abc import Callable

from opendbc.car.structs import car


def mazda(CP: car.CarParams) -> str:
  # the radar's CRZ_INFO, 50 Hz on the main bus: stock+OP sends its copy behind each one, and the PCM takes the copy
  # only if it gets there before it has read the radar's own next frame (reports/mazda-pcm-crz-info.md)
  return "539 0 20" if CP.openpilotLongitudinalControl else ""


# brand: CarParams -> "address bus period_ms", "" for none. The period must be a multiple of pandad's 10 ms
FRAMES: dict[str, Callable[[car.CarParams], str]] = {
  "mazda": mazda,
}


def can_align_frame(CP: car.CarParams) -> str:
  return FRAMES[CP.brand](CP) if CP.brand in FRAMES else ""
