# Validating the PCM's CRZ_INFO acceptance with the radar silenced

**Goal.** Confirm that the CX-5's PCM accepts openpilot's `CRZ_INFO` counter and checksum when openpilot owns the
radar, and characterise the counter rule that the race probe ([radar_probe.py](../opendbc_repo/opendbc/car/mazda/radar_probe.py))
could only infer. The counter race runs while the stock radar is still driving, so its echo is confounded by the
radar's own frame on the bus. Once the radar is silenced through the UDS takeover
([radar_takeover.py](../opendbc_repo/opendbc/car/mazda/radar_takeover.py)), openpilot is the sole sender of `CRZ_INFO`,
and the PCM's `CRZ_EVENTS` is an unconfounded readback.

**The readback.** `CRZ_EVENTS` (0x21F) is sent by the PCM at 50 Hz on the same 20 ms grid as `CRZ_INFO` (0x21B), so it
keeps coming while the radar is silenced. Its `ACCEL_REQUEST` is the accel the PCM forwards to the DSC and follows the
`ACCEL_CMD` of the frames it accepts. No field reports the accepted counter, so acceptance is carried in the accel
payload. `CRZ_EVENTS.ACCEL_CMD` is only a coarse copy of `ACCEL_REQUEST` (about 1/128 m/s² per bit: −52 ↔ −0.399,
−11 ↔ −0.079), not an independent echo of our command, so it is not an acceptance signal.

## What the first drive showed

The first owned drive (routes `0000004a`, `0000004b`, `00000050`) used a staircase design: every burst frame carried a
distinct braking rung, −0.1 m/s² apart, scored by whether `ACCEL_REQUEST` matched the sent value on the next row.
Every test read 0 accepted. The per-frame data explain why, and settle the main question:

- **The PCM takes openpilot's commands.** During the gap openpilot sent 0.0 and `ACCEL_REQUEST` read 0.001; during a
  burst it moved negative along the staircase. Both had `STOPPING` forced, so the movement came from our `ACCEL_CMD`,
  not the hold. With the radar silenced nothing else was commanding it, so openpilot's normal monotonic counter and
  checksum are accepted.
- **At a stop the PCM is rate-limited.** `ACCEL_REQUEST` moves about 0.08 m/s² per 20 ms (about 4 m/s³) and updates
  every other 50 Hz row. The staircase stepped 0.1 m/s² per 20 ms (5 m/s³), so the output never caught up and never
  matched row for row. Dropping one frame from a falling staircase barely changes such an output, so the per-frame
  counter tests could not be read. The race-probe routes, moving, showed a +0.5 m/s² step within one row, so the limit
  looks specific to the stop.

## Design

A rate limiter answers a short input pulse with a dip of up to its slew rate times the pulse length, and stays flat
when the input does not change. So each test settles on a flat baseline and marks one frame.

- **Settle.** Every probe frame sends `GAP_ACCEL` = 0.0 m/s², and 25 clean monotonic frames (0.5 s) precede each test
  so `ACCEL_REQUEST` sits flat and the PCM's last-accepted counter is well defined.
- **Mark one frame.** Only the frame under test sends `DIP_ACCEL` = −0.3 m/s², a gentle braking dip, and is sent as
  4 identical copies (same counter, payload and checksum validity), 80 ms. Accepted, it drives the PCM's target to −0.3
  for 80 ms and `ACCEL_REQUEST` dips about 0.25–0.3 m/s² below the baseline. Rejected, the PCM state does not change, the
  identical copies are rejected too, and `ACCEL_REQUEST` stays flat. The dip is about 250 times the echo's resolution.
- **Braking only.** The baseline is zero and every marked frame brakes, so no probe frame asks the car to move.
- **Resync.** After the marked run the counter resumes one past the last prefix frame, so if the marked frame was
  rejected the PCM is back in step at once.
- **Positive control.** Every cycle includes a clean, valid-counter marked frame that must be accepted. A flat control
  means the read is failing, and then no other result can be trusted.

### The tests

Run in turn while the probe is active. The prefix frames are baseline 0.0 with the gap's monotonic counter; the delta
is the marked counter minus the counter of the frame just before it, mod 16, which is how the scorer names each event.

| Test | Counters | Delta | What it answers |
| --- | --- | --- | --- |
| `control` | k, k+1, k+2, then k+3 | 1 | Positive control: a valid next counter must be accepted. |
| `checksum` | k, k+1, k+2, then k+3 with a wrong checksum | 1, bad checksum | Is the checksum gated? Rejected means yes, and our checksum, accepted on control, is right. |
| `reappear` | k, k+1, k+2, then k+1 | 15 | Does a stale lower counter get back in? Accepted means jumping ahead does not outrun the radar. |
| `repeat` | k, then k | 0 | Is an exact repeat of the last counter dropped? |
| `window` | k … k+3, then k+1 | 14 | How deep is the counter memory? |
| `skip` | k, k+1, k+2, then k+4 | 2 | Is a strict +1 increment required? |

Reading the counter tests together:

- `reappear`, `window` and `skip` accepted, `repeat` rejected: the PCM rejects only the exact last counter, the rule the
  race assumes, and a stale radar frame gets back in.
- `skip` rejected: strict +1; then `reappear` and `window` should be rejected too.
- `reappear` rejected but `window` accepted: the PCM remembers only a short history of counters.

## Apparatus

- [acceptance_probe.py](../opendbc_repo/opendbc/car/mazda/acceptance_probe.py): the developer-only harness,
  `AcceptanceProbe`, off by default, armed by the `MazdaAcceptanceProbe` param. While openpilot owns the radar, is
  engaged, the car is stopped and the driver is off the gas, it overrides the **bus-0** `CRZ_INFO` counter and
  `ACCEL_CMD` with the tests above. Bus 2 (the camera) always gets the clean monotonic frame, so a malformed counter or
  wrong checksum never reaches the camera. A test stops at once if ownership, engagement or standstill is lost.
- [carcontroller.py](../opendbc_repo/opendbc/car/mazda/carcontroller.py): while the probe injects, the frames are
  engaged (so the PCM processes them) but force the stop hold, `STOPPING` on and no `RESUME_UNLATCHING`, so the car
  stays at 0 and openpilot's set-speed pull cannot launch it. Pressing the gas ends the probe and hands control back;
  holding the brake does not.
- Onroad: a top-center banner reads "acceptance armed" when the param is on and "ACCEPTANCE ACTIVE" while the probe
  injects. A light beside it blinks green for each request judged accepted and red for each judged rejected, with the
  test name next to it. Expect control green. Red on `checksum` or `repeat` is an answer, not a malfunction.
- [mazda_acceptance_scan.py](../tools/scripts/car/mazda_acceptance_scan.py): the offline scorer. It decodes openpilot's
  sent `CRZ_INFO` (from `sendcan`) and the PCM's `CRZ_EVENTS` (from `can`) by hand, since the deliberately malformed
  frames would be dropped by `CANParser`. It finds each marked run (two or more identical-counter −0.3 copies right
  after a 0.0 frame, which openpilot's own braking never produces), names the test by its delta, and judges it ACCEPTED
  if `ACCEL_REQUEST` drops at least 0.1 m/s² below its value at the run's start within 250 ms, otherwise rejected.
  Logs from the staircase design are not scoreable by this version.
- [carstate.py](../opendbc_repo/opendbc/car/mazda/carstate.py): `CRZ_EVENTS` is declared at 50 Hz in the long-control
  parser so the echo is freshness-checked in `can_valid`.

## Running it

1. On a closed, flat, empty area with at least 30 m clear ahead and no gradient, set the `MazdaAcceptanceProbe` param.
   The banner reads "acceptance armed".
2. Engage openpilot (not stock cruise) and hold distance-plus for two seconds to take over the radar. The owner
   indicator must show openpilot.
3. Come to a stop and stay engaged. The banner reads "ACCEPTANCE ACTIVE" and the light starts blinking per request.
   Keep a foot over the brake; with the radar silenced the driver is the only fallback. Leave it running for a few
   minutes so each test repeats.
4. Press the gas or clear the param to end it, then record and score:
   `python3 tools/scripts/car/mazda_acceptance_scan.py --route /path/to/route`, or on a raw CAN dump
   `python3 tools/scripts/car/mazda_acceptance_scan.py drive.txt`.

The scorer prints one line per marked frame (test, delta, checksum, baseline, minimum, verdict), a per-test tally, a
check that the control was accepted every time, and what each result means.

## Limits

- **The control gates everything.** If `control` is not accepted every time, the read is not working (for example
  the dip is too small at that stop), and flat results on the other tests mean nothing.
- **Counter and checksum are not separable while owned** except through the `checksum` test, which varies only the
  checksum; the counter tests keep it correct.
- **Stationary only.** The probe gates on standstill and the slew limit was measured at a stop. A moving run, where
  the PCM follows within one row, is a separate deliberate change.
- **This is live control, not a passive probe.** Unlike the race probe, which keeps the radar driving as a safety net,
  once owned there is no radar fallback.
