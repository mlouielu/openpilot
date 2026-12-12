from openpilot.system.policerecd import PoliceRecording, ENGINE_OFF_LIMIT_S, LONG_PRESS_S


def hold(rec: PoliceRecording, t: float, ignition: bool = True, held_s: float = LONG_PRESS_S) -> float:
  """hold the distance button for held_s, updating at 100 Hz, and release it"""
  rec.button(True, t)
  end = t + held_s
  while t < end:
    t += 0.01
    rec.update(t, ignition)
  rec.button(False, t)
  rec.update(t, ignition)
  return t


class TestPoliceRecording:
  def test_long_press_arms_and_disarms(self):
    rec = PoliceRecording()
    rec.update(0., True)
    t = hold(rec, 1.)
    assert rec.armed
    hold(rec, t + 1.)
    assert not rec.armed

  def test_short_press_does_nothing(self):
    rec = PoliceRecording()
    rec.update(0., True)
    hold(rec, 1., held_s=LONG_PRESS_S - 0.2)
    assert not rec.armed

  def test_one_toggle_per_hold(self):
    rec = PoliceRecording()
    rec.update(0., True)
    hold(rec, 1., held_s=LONG_PRESS_S * 3)
    assert rec.armed

  def test_engine_off_starts_the_clock(self):
    rec = PoliceRecording()
    rec.update(0., True)
    t = hold(rec, 1.)
    assert rec.stop_at is None
    rec.update(t + 10., False)
    assert rec.engine_off_while_armed
    assert rec.stop_at == t + 10. + ENGINE_OFF_LIMIT_S
    rec.update(t + 11., False)
    assert not rec.engine_off_while_armed

  def test_disarms_after_the_limit(self):
    rec = PoliceRecording()
    rec.update(0., True)
    t = hold(rec, 1.)
    rec.update(t + 1., False)
    assert rec.update(t + ENGINE_OFF_LIMIT_S, False)
    assert not rec.update(t + 1. + ENGINE_OFF_LIMIT_S, False)
    assert rec.stop_at is None

  def test_engine_back_on_disarms(self):
    rec = PoliceRecording()
    rec.update(0., True)
    t = hold(rec, 1.)
    rec.update(t + 1., False)
    assert not rec.update(t + 300., True)

  def test_armed_from_the_screen_while_off(self):
    rec = PoliceRecording()
    rec.update(0., False)
    rec.set_armed(True, 5., False)
    assert rec.stop_at == 5. + ENGINE_OFF_LIMIT_S
    assert rec.update(6., False)
    assert not rec.engine_off_while_armed

  def test_still_armed_after_a_restart_with_the_engine_off(self):
    rec = PoliceRecording(armed=True)
    assert rec.update(0., False)
    assert rec.stop_at == ENGINE_OFF_LIMIT_S
    assert not rec.engine_off_while_armed  # no bookmark, the stop was in an earlier boot

  def test_armed_while_driving_stays_armed(self):
    rec = PoliceRecording(armed=True)
    assert rec.update(0., True)
    assert rec.update(3600. * 5, True)
