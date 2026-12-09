from opendbc.car.can_definitions import CanData
from openpilot.common.test import OpenpilotTestCase
from opendbc.car.structs import car
from openpilot.selfdrive.car.brake_lights import BrakeLights, MAZDA_BRAKE, MAZDA_TRACTION, MAZDA_PT_BUS


def frame(address: int, dat: bytes, src: int = MAZDA_PT_BUS) -> list[tuple[int, list[CanData]]]:
  return [(0, [CanData(address, dat, src)])]


class TestBrakeLights(OpenpilotTestCase):
  def test_pedal_fallback(self):
    bl = BrakeLights(car.CarParams(brand="toyota"))
    bl.update(frame(MAZDA_TRACTION, bytes([0, 0, 0, 0, 0, 0, 0x80, 0])))
    assert not bl.on(car.CarState(brakePressed=False))
    assert bl.on(car.CarState(brakePressed=True))

  def test_mazda_car_braking(self):
    bl = BrakeLights(car.CarParams(brand="mazda"))
    bl.update(frame(MAZDA_TRACTION, bytes([0, 0, 0, 0, 0, 0, 0x80, 0])))
    assert bl.on(car.CarState(brakePressed=False))
    bl.update(frame(MAZDA_TRACTION, bytes([0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x7f, 0xff])))
    assert not bl.on(car.CarState(brakePressed=False))
    assert bl.on(car.CarState(brakePressed=True))

  def test_mazda_pressure(self):
    bl = BrakeLights(car.CarParams(brand="mazda"))
    # (PEDAL_BRAKE_COUNTER - 1) * 128 + BRAKE_PRESSURE - 24, with counter 2 and pressure 32
    bl.update(frame(MAZDA_BRAKE, bytes([0, 0, 0, 0x01, 0x20, 0, 0, 0])))
    assert bl.pressure == 136
    # upper bits of byte 3 aren't part of it
    bl.update(frame(MAZDA_BRAKE, bytes([0, 0, 0, 0xfc, 0x98, 0, 0, 0])))
    assert bl.pressure == 0

  def test_mazda_ignores_other_buses(self):
    bl = BrakeLights(car.CarParams(brand="mazda"))
    bl.update(frame(MAZDA_TRACTION, bytes([0, 0, 0, 0, 0, 0, 0x80, 0]), src=2))
    bl.update(frame(MAZDA_BRAKE, bytes([0, 0, 0, 0x01, 0x20, 0, 0, 0]), src=2))
    assert not bl.car_braking
    assert bl.pressure == 0
