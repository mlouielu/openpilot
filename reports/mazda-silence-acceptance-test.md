# Validating the PCM's CRZ_INFO acceptance with the radar silenced

**Goal.** Confirm that the CX-5's PCM accepts openpilot's `CRZ_INFO` counter and checksum when openpilot owns the
radar, and characterise the counter rule that the race probe ([radar_probe.py](../opendbc_repo/opendbc/car/mazda/radar_probe.py))
could only infer. The counter race runs while the stock radar is still driving, so its echo is confounded by the
radar's own frame on the bus. Once the radar is silenced through the UDS takeover
([radar_takeover.py](../opendbc_repo/opendbc/car/mazda/radar_takeover.py)), openpilot is the sole sender of `CRZ_INFO`,
and the PCM's `CRZ_EVENTS` is an unconfounded readback.

**Why the readback works.** `CRZ_EVENTS` (0x21F) is sent by the PCM, measured at 50 Hz on the same 20 ms grid as
`CRZ_INFO` (0x21B). Because it is the PCM's, it keeps coming while the radar is silenced. `ACCEL_REQUEST` is the accel
the PCM forwards to the DSC; it follows the `ACCEL_CMD` of the frame the PCM accepted, one 50 Hz cycle (20 ms) later.
Each test burst gives every frame a distinct `ACCEL_CMD`, a gentle braking staircase, so the echo names exactly which
sent frame the PCM latched. There is no field in `CRZ_EVENTS` that reports the accepted counter, so identity is carried
in the accel payload.

## Apparatus

- [acceptance_probe.py](../opendbc_repo/opendbc/car/mazda/acceptance_probe.py): a developer-only harness,
  `AcceptanceProbe`, off by default (`carcontroller.acceptance_probe_enabled`). While openpilot owns the radar, is
  engaged, the car is stopped, and the driver is off the gas, it overrides the **bus-0** `CRZ_INFO` counter and
  `ACCEL_CMD` with scheduled test bursts. The injected frames are engaged (so the PCM processes them) but force the
  stop hold — `STOPPING` on, no `RESUME_UNLATCHING` — so the car stays at 0 and the set-speed pull cannot launch it
  while the probe runs; pressing the gas ends the probe and hands control back. Bus 2 (the camera) always gets the
  clean monotonic frame, so a malformed counter or wrong checksum never reaches the camera. Each burst is preceded by
  a 1 s gap of clean monotonic frames so the PCM's last-accepted counter is well defined, and a burst stops at once if
  ownership or standstill is lost.
- [mazda_acceptance_scan.py](../tools/scripts/car/mazda_acceptance_scan.py): the offline scorer. It reads the route's
  raw CAN, decodes openpilot's sent `CRZ_INFO` (from `sendcan`) and the PCM's `CRZ_EVENTS` (from `can`) by hand, since
  the deliberately malformed frames would be dropped by `CANParser`, pairs each sent frame with the next echo, groups
  frames into bursts, and reports which the PCM accepted.
- [carstate.py](../opendbc_repo/opendbc/car/mazda/carstate.py): `CRZ_EVENTS` is now declared at 50 Hz in the
  long-control parser so the echo is freshness-checked in `can_valid`, instead of being parsed best-effort.

## The tests

Run in turn, cycling while the toggle is on. Offsets are relative to each burst's base counter k.

| Test | Counters | What it answers |
| --- | --- | --- |
| `waveform` | k, k+1, ... k+7 | Does a clean monotonic owned stream get accepted and actuated (acceptance plus the ACCEL_REQUEST actuation)? |
| `checksum` | k, k+1, k+2, k+3, k+4, two middle frames with a wrong checksum | Is the checksum actually gating acceptance? The echo should drop out on the bad frames and resume after. |
| `counter_reappear` | k, k+1, k+2, k+1, k+3 | The proposed sequence. Does a stale lower counter (k+1 after k+2) get back in? If yes, jumping ahead does not outrun the radar. |
| `counter_repeat` | k, k | Is the exact repeat of the last accepted counter the only thing rejected? |
| `counter_window` | k, k+1, k+2, k+3, k+1 | The reappearance three frames back: how deep is any counter memory? |

Reading the three counter tests together separates the candidate rules:

- Accepts the reappearing k+1 in `counter_reappear` and k+3 in `counter_window`: the PCM rejects only the exact last
  counter. This is the rule the race assumes, and it means a stale radar frame is accepted, so you do not outrun it.
- Rejects k+1 in `counter_reappear` and k+3 in `counter_window`: strict +1 increment.
- Rejects k+1 in both reappear and window but accepts k+3: a counter-history window at least two deep.

## Running it

1. On a closed, flat, safe area, stopped and in drive, foot on the brake, let openpilot take over the radar so it is
   owned and engaged. Set `acceptance_probe_enabled = True`.
2. Drive nothing. The staircase is gentle braking (0 to −0.8 m/s²) against a held stop, so a rejected frame simply
   holds the previous tiny value. The driver is the only fallback, since the radar is gone while owned.
3. Record the route. Set the toggle back off.
4. Score: `python3 tools/scripts/car/mazda_acceptance_scan.py --route "<route>"`, or on a raw CAN dump
   `python3 tools/scripts/car/mazda_acceptance_scan.py drive.txt`.

## Open question and limits

- **Acceptance versus actuation at standstill.** `ACCEL_CMD` echo is the direct acceptance signal; `ACCEL_REQUEST` is
  the actuation the PCM forwarded. At a held standstill the PCM's stop logic may mute `ACCEL_REQUEST` so it does not
  track our staircase even when the frame was accepted. The scorer prints both `ACCEL_REQUEST` and the raw `ACCEL_CMD`
  echo per frame so acceptance can still be read if the actuation is muted. The `waveform` test is the one that most
  wants a later moving run to see `ACCEL_REQUEST` track; the counter and checksum tests are readable stopped.
- **Counter and checksum are not separable while owned.** When owned, either a bad counter or a bad checksum causes the
  same drop. The `checksum` test isolates the checksum by varying only it; the counter tests keep the checksum correct.
- **This is live control, not a passive probe.** Unlike the race probe, which keeps the radar driving as a safety net,
  once owned there is no radar fallback. Stationary first; a moving run needs the standstill gate in the car controller
  widened deliberately.
- **Moving the test off standstill** is a separate, deliberate change. The harness gates on `standstill` today.
