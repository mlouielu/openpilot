from openpilot.system.sentryd import Sentry, SentrySettings, MotionDetector, COOLDOWN_S, DT, WARNING_COUNT, WINDOW_S, power_sample

DEFAULTS = SentrySettings()
ARM_DELAY_S, CLIP_S, SENSITIVITY = DEFAULTS.arm_delay_s, DEFAULTS.clip_s, DEFAULTS.sensitivity

STILL = (0., 0., 9.81)


def shake(i: int) -> tuple[float, float, float]:
  return (0., 0., 9.81 + (SENSITIVITY * 2 if i % 2 else 0.))


def run(sentry: Sentry, t: float, seconds: float, parked: bool = True, moving: bool = False) -> tuple[float, int]:
  """step at 10 Hz, returns the time after and how many clips started"""
  clips = 0
  for i in range(round(seconds / DT)):
    t += DT
    clips += sentry.update(t, parked, shake(i) if moving else STILL)
  return t, clips


def armed_sentry(settings: SentrySettings = DEFAULTS) -> tuple[Sentry, float]:
  sentry = Sentry(settings)
  t, _ = run(sentry, 0., settings.arm_delay_s + 1.)
  return sentry, t


class TestMotionDetector:
  def test_small_changes_are_ignored(self):
    m = MotionDetector()
    assert not any(m.update(i * DT, (0., 0., 9.81 + (SENSITIVITY / 2 if i % 2 else 0.))) for i in range(100))

  def test_sustained_motion_is_an_event(self):
    m = MotionDetector()
    events = [m.update(i * DT, shake(i)) for i in range(WARNING_COUNT + 1)]
    assert events.index(True) == WARNING_COUNT

  def test_event_says_what_triggered_it(self):
    m = MotionDetector()
    for i in range(WARNING_COUNT + 1):
      m.update(i * DT, shake(i))
    assert m.last_event == {"peak": round(SENSITIVITY * 2, 3), "triggers": WARNING_COUNT, "window_s": round((WARNING_COUNT - 1) * DT, 1),
                            "sensitivity": SENSITIVITY}

  def test_triggers_spread_out_too_far_are_not_an_event(self):
    m = MotionDetector()
    t = 0.
    for _ in range(WARNING_COUNT * 2):
      m.update(t, STILL)
      assert not m.update(t + DT, shake(1))
      t += WINDOW_S / (WARNING_COUNT - 1) + 1.


class TestSentry:
  def test_motion_before_arming_is_ignored(self):
    sentry = Sentry()
    _, clips = run(sentry, 0., ARM_DELAY_S - 5., moving=True)
    assert clips == 0

  def test_motion_once_armed_records_a_clip(self):
    sentry, t = armed_sentry()
    t, clips = run(sentry, t, 5., moving=True)
    assert clips == 1 and sentry.recording
    assert sentry.trigger is not None and sentry.trigger["triggers"] == WARNING_COUNT
    t, _ = run(sentry, t, CLIP_S)
    assert not sentry.recording

  def test_no_new_clip_while_recording_or_settling(self):
    sentry, t = armed_sentry()
    t, clips = run(sentry, t, CLIP_S + COOLDOWN_S - 1., moving=True)
    assert clips == 1
    t, clips = run(sentry, t, 10., moving=True)
    assert clips == 1

  def test_clips_per_hour_are_capped(self):
    sentry, t = armed_sentry()
    t, clips = run(sentry, t, 3600. - ARM_DELAY_S - 10., moving=True)
    assert clips == DEFAULTS.clips_per_hour

  def test_engine_on_disarms(self):
    sentry, t = armed_sentry()
    t, _ = run(sentry, t, 1., parked=False)
    t, clips = run(sentry, t, 5., moving=True)
    assert clips == 0

  def test_stale_sensor_disarms(self):
    sentry, t = armed_sentry()
    sentry.update(t + DT, True, None)
    t, clips = run(sentry, t + DT, 5., moving=True)
    assert clips == 0

  def test_settings(self):
    settings = SentrySettings(clip_s=15., sensitivity=SENSITIVITY * 1.5, arm_delay_s=30., clips_per_hour=5)
    sentry, t = armed_sentry(settings)
    t, clips = run(sentry, t, 5., moving=True)
    assert clips == 1
    t, _ = run(sentry, t, 15.)
    assert not sentry.recording

  def test_low_sensitivity_ignores_small_motion(self):
    sentry, t = armed_sentry(SentrySettings(sensitivity=SENSITIVITY * 3))
    t, clips = run(sentry, t, 30., moving=True)
    assert clips == 0

  def test_states(self):
    sentry = Sentry()
    sentry.update(0., False, STILL)
    assert sentry.state == "off" and sentry.arms_at is None
    t, _ = run(sentry, 0., 1.)
    assert sentry.state == "arming" and sentry.arms_at == DT + ARM_DELAY_S
    t, _ = run(sentry, t, ARM_DELAY_S)
    assert sentry.state == "armed"
    t, _ = run(sentry, t, 5., moving=True)
    assert sentry.state == "recording"
    sentry.update(t + DT, False, STILL)
    assert sentry.state == "recording"  # a clip runs out even when the engine starts
    sentry.update(t + CLIP_S, True, None)
    assert sentry.state == "no sensor"


class TestPowerLog:
  def test_sample_units(self):
    sample = power_sample(1765500000, 12460, 18_250_000, 2.437, False, shutdown=True)
    assert sample == {"time": 1765500000, "voltage": 12.46, "budget_wh": 18.2, "draw_w": 2.44, "ignition": False, "shutdown": True}
