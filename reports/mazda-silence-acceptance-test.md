# A twin of the PCM's CRZ_INFO check, probed with the radar silenced

**Goal.** Build a model, a twin, of how the CX-5's PCM decides which `CRZ_INFO` (0x21B) frames it acts on, good enough
to try race strategies against a live radar offline before anything runs on the road. With the radar silenced through
the UDS takeover ([radar_takeover.py](../opendbc_repo/opendbc/car/mazda/radar_takeover.py)) openpilot is the only
sender of `CRZ_INFO`, so every frame the PCM sees is one we chose, and the PCM's `CRZ_EVENTS` (0x21F) shows what it did.

**The readback.** `CRZ_EVENTS` is the PCM's own message, 50 Hz, so it keeps coming once the radar is silenced. Its
`ACCEL_REQUEST` follows the `ACCEL_CMD` of the frame the PCM acts on. Its `ACCEL_CMD` field is only a coarse copy of
`ACCEL_REQUEST` (about 1/128 m/s² per bit), not an echo of what we sent.

## What the drives so far showed

- **First owned drive** (routes `0000004a`, `0000004b`, `00000050`, staircase design). The PCM takes openpilot's
  commands: `ACCEL_REQUEST` sat at 0.001 under our 0.0 and moved negative with our staircase, with `STOPPING` forced
  either way. At a stop it is rate-limited, about 0.08 m/s² per 20 ms (about 4 m/s³), and updates every other 50 Hz
  row, so a command changing every frame never matches it row for row. Moving (race-probe routes 47/48) a +0.5 m/s²
  step showed within one row, so the limit looks specific to the stop.
- **Marked-frame drive** (one frame under test per burst, held as a −0.3 m/s² dip). About 19 trials each:

| Step from the last accepted counter | Test | Accepted |
| --- | --- | --- |
| +1 | control | 19 / 19 |
| +1, wrong checksum | checksum | 0 / 19 |
| 0 | repeat | 0 / 19 |
| −1 | reappear | 19 / 19 |
| −2 | window | 18 / 18 |
| +2 | skip | 18 / 18 |

  So the PCM takes a frame when its checksum is right and its counter differs from the last one it accepted. That is
  only steps −2 to +2, and only frames 20 ms apart. Two things are still unknown: the rule across all 16 steps, and what
  the PCM does with two frames that arrive close together, which is what a race against a live radar depends on.

## Design

Every test rests on a baseline (`GAP_ACCEL`, 0.0 m/s²) and gives the frames whose fate it asks about the braking value
`DIP_ACCEL` (−0.3 m/s²), held for 80 ms. If the PCM ends up acting on a dip frame, `ACCEL_REQUEST` dips about 0.25
below its baseline; if not, it stays flat. A rate limiter answers a single 20 ms frame with at most one 0.08 step, which
every-other-row sampling can miss, so the hold stretches it. Every frame holds or brakes; none asks the car to move.

**Tags.** Each test is preceded by a gap of 16 baseline frames at 50 Hz whose counters rise by one. The last one, the
tag, sends −(i + 1)/1024 m/s² where i is the test's index, and its counter is L, the last accepted counter the test
starts from. The scorer reads the test and L straight off the tag. A tag is at most −0.03 m/s², lost in the baseline,
and costs no extra wrong-checksum frames. After a test the counter resumes at the first value that is neither L nor any
counter the test sent, which every candidate rule accepts, so the PCM resyncs at once. The gap is 16 frames rather than
15, and steps one counter further once per round, so each test meets all 16 values of L, the wrap from 15 to 0 included.

**Timing.** The probe runs every control frame (100 Hz) and owns bus 0's `CRZ_INFO` while it runs, so it can send two
frames back to back in one control frame or 10 ms apart. Bus 2 (the camera) keeps its normal frame. The car controller
forces the stop hold (`STOPPING` on, no `RESUME_UNLATCHING`) on every probe frame, so the set-speed pull can't launch the
car; pressing the gas ends the probe and hands control back, holding the brake doesn't.

### The tests

25 tests, one round in 9.8 s:

| Test | Frames after the tag | What it answers |
| --- | --- | --- |
| `step+1` | L+1, dip, held | the positive control: must dip, or the read is broken |
| `step+0` | L, dip, held | the repeat |
| `step+2` … `step+8`, `step-7` … `step-1` | L+d, dip, held | the rule across all 16 steps |
| `checksum` | L+1, dip, wrong checksum, held | is the checksum checked |
| `same dip1st` | L+1 dip, L+1 baseline, one control frame | does a same-counter frame later in one cycle get dropped |
| `same dip2nd` | L+1 baseline, L+1 dip, one control frame | the same, the other way round |
| `diff dip1st` | L+1 dip, L+2 baseline, one control frame | is the earlier frame of a cycle overridden |
| `diff dip2nd` | L+1 baseline, L+2 dip, one control frame | is the later frame of a cycle taken |
| the four above with `10ms` | the same frames 10 ms apart | does spacing within a PCM cycle matter |

A pair is held by copies of its second frame's counter carrying its first frame's accel. Each candidate behavior below
either drops those copies or answers them the way it answered the pair, and the twin replays them anyway.

## The twin

[mazda_pcm_twin.py](../tools/scripts/car/mazda_pcm_twin.py). A candidate model is a counter rule and a processing behavior:

| Rule | Accepts a frame with a right checksum when (counter − last accepted) mod 16 is |
| --- | --- |
| `differs` | anything but 0 (the marked-frame result) |
| `e2e1` | exactly 1 |
| `e2e7` | 1 to 7 |

`e2e1` and `e2e7` are the counter check of the AUTOSAR E2E protection profiles 1 and 2 (E2E_P01Check / E2E_P02Check
with MaxDeltaCounter 1 or 7: a repeat is REPEATED, a larger step WRONGSEQUENCE, both discarded), the standard
automotive alternative, so they are the ones to rule out.

| Behavior | Which frames get checked |
| --- | --- |
| `event` | every frame, as it arrives, in order |
| `latest5`, `latest10`, `latest20`, `latest40` | one per 5, 10, 20 or 40 ms tick: the last received since the previous tick |
| `first5`, `first10`, `first20`, `first40` | one per tick: the first received since the previous tick |

The 5 and 10 ms behaviors model a receive buffer (one CAN mailbox per id) the PCM reads faster than the 50 Hz frames
arrive, so a newer frame overwrites one not yet read. Drive 0000005d called for them: two frames sent back to back
resolved to the later one whatever its counter, while two sent 10 ms apart were both read in order. That is a buffer
overwritten by a newer frame and read every 10 ms or less, not any of the 20/40 ms behaviors.

An accepted frame sets the target to its `ACCEL_CMD`; the output steps toward it every 20 ms by at most 0.08 m/s². The
PCM's tick and output phases can't be observed, so each prediction is averaged over 10 phases, giving a probability of
a dip for every test in the log. The twin replays every `CRZ_INFO` the PCM received, ours and the stock radar's if it
talked, continuously, so the rule's state carries across tests.

The same-tick pairs separate the behaviors, the sweep separates the rules:

| | same dip1st | same dip2nd | diff dip1st | diff dip2nd |
| --- | --- | --- | --- | --- |
| `event` | dip | flat | flat | dip |
| `latest20` | flat | dip | flat | dip |
| `first20` | dip | flat | dip | flat |

With 10 ms between the frames, `event` gives the same answers and the sampled behaviors depend on where the tick falls.

**Model selection.** All 27 models (9 behaviors × 3 rules) are ranked by the log-likelihood of the observed dips,
Σ y log p + (1 − y) log(1 − p) with p clipped to [0.05, 0.95], the standard way to choose between candidate models in
system identification. On synthetic logs the twin recovers the model that generated them; a 5-minute log takes about
1.3 s. Drive 0000005d fit `latest10+differs` (or `latest5`): accept iff the counter differs from the last accepted,
read from an overwriting buffer every 10 ms or less.

## Racing a live radar (simulation)

`mazda_pcm_twin.py` can replay a race against a live radar offline, so a strategy is checked before it touches the
road. The radar keeps sending `CRZ_INFO`, so its emergency braking survives. Right after each radar frame a copy goes
out with the next counter and an arbitrated accel; once the PCM reads the copy, the radar's own next frame repeats that
counter and is dropped. Arbitration (`arbitrate_emergency`) passes openpilot's cruise command through, but lets the
radar win whenever it brakes harder than a threshold, so a hard brake is never weakened.

`simulate_race` feeds the radar stream and the copies through the fitted model and reports, over the unobservable
phases: how often openpilot owns the command, whether the raced output still reaches the radar's hardest braking, and
the onset lag, the brief extra braking delay at a brake's start because the raced car begins from openpilot's cruise
accel rather than the radar's. The onset lag is a transient bounded by how much more accel openpilot held; it does not
weaken the final brake. On a 1 s brake to −3.0 with openpilot cruising at +0.3, panda timing (0.5 ms) owns every window
and still reaches −3.0, while openpilot-in-Python timing (16 ms) owns under half. That is why a race belongs in the
panda, and why the panda must still take the more negative command during emergency braking.

## The radar shadow: openpilot's acceleration with the radar alive

[radar_shadow.py](../opendbc_repo/opendbc/car/mazda/radar_shadow.py) is the race above on the car, sent from
openpilot, with no change to the panda. It is off by default (`MazdaRadarShadow`), and it never silences the radar.

**When it sends.** The radar has the bus, the driver's own MRCC is engaged, openpilot is engaged with longitudinal
active, and no pedal is pressed. On the control frame a radar `CRZ_INFO` arrives in, a copy goes out on bus 0 with the
counter one further and openpilot's `ACCEL_CMD`. Every other bit is the radar's. `CRZ_CTRL`, the tracks and bus 2 stay
the radar's.

**What it sends.** Each element is a named technique, apart from the thresholds:

| Element | Basis |
| --- | --- |
| The copy carries min(radar, openpilot) while the radar brakes hard, and at a standstill | Selector (override) control: Åström & Hägglund, *Advanced PID Control* (2006). Priority of collision mitigation over ACC: ISO 22839, UN R152 |
| Priority taken below −1.5, given back above −1.0 m/s² | Hysteresis switching against chatter: Liberzon, *Switching in Systems and Control* (2003) |
| The command starts at the radar's and rises by at most 4 m/s³; falling is never limited | Bumpless transfer: Hanus, Kinnaert & Henrotte, *Automatica* 23(6), 1987 |
| The plan is shaped by the same `LongControl` as when openpilot owns the radar | Stock command statistics, as there |
| **Heuristic:** the −1.5 and −1.0 thresholds | The values the simulation was run with. Grounded alternatives: the pure low select (openpilot may only brake more than the radar), or a threshold from the radar's own command statistics once its emergency path is identified |

**When it doesn't.** No copy goes out for a frame that isn't the radar's engaged frame with a checksum reproduced
here, that carries a stop or unlatch bit (the radar's stop and go stay whole), or whose command is outside
−3.5 to +2.0 m/s². With no copy, the radar's next frame is taken again: the fallback is the stock car.

**What to expect from openpilot's timing.** A copy leaves 3 to 16 ms after the radar's frame. Against
`latest10+differs`, the slowest read that fits drive 5d, with the car's own arbitration
(`python3 tools/scripts/car/mazda_pcm_twin.py`):

| Copy delay | openpilot owns | Full radar brake reached |
| --- | --- | --- |
| 0.5 ms (a panda would) | 100 % | yes |
| 3 ms | 100 % | yes |
| 8 ms | 100 % | yes |
| 12 ms | 84 % | yes |
| 16 ms | 45 % | yes |

A cycle openpilot loses carries the radar's own command for 20 ms, so the two commands mix when the delay is long. A
faster read by the PCM (5 ms fits drive 5d as well) loses fewer.

**Not yet known, and not covered by the simulation.**

- Where the radar's emergency braking travels. If it is a message of its own, the shadow doesn't touch it. If it is
  `CRZ_INFO.ACCEL_CMD`, the low select keeps it, with the onset lag above. Neither has been observed on the car.
- Everything the twin knows was measured stopped, with the radar silenced. Moving acceptance rests on drives 47 and 48.
- The panda doesn't enforce the low select. It checks the copy like any `CRZ_INFO`: −3.5 to +2.0 m/s², and engaged
  only while controls are allowed.
- Set speed and following distance are still the radar's to show on the cluster; openpilot follows the same set speed
  (`pcmCruise`) and the stock distance bars.

**Running it.** Set `MazdaRadarShadow`, leave the radar with stock (no held distance-plus), and engage MRCC as usual.
The banner reads "radar shadow armed", then "OP ACC + RADAR" while copies go out, and "RADAR BRAKING" while the radar's
braking has priority. Pressing either pedal, cancelling, or disengaging openpilot stops the copies at once.

## Apparatus

- [acceptance_probe.py](../opendbc_repo/opendbc/car/mazda/acceptance_probe.py): the tests, the tags, the schedule and the
  live dip judgment, off by default. `MazdaAcceptanceProbe` (param) turns it on through `card.py`.
- [mazda_acceptance_scan.py](../tools/scripts/car/mazda_acceptance_scan.py): finds every tagged test in a route, judges
  it, checks from the panda's echoes (src 128) that each pair went out in the order sent, and fits the twin. It loads
  `acceptance_probe.py` from the opendbc checkout, so the test definitions live in one place.
- Onroad, a banner reads "acceptance armed", or "ACCEPTANCE ACTIVE" while the probe injects. Beside it a light flashes
  green when a test dipped and red when it stayed flat, with the test's name. Red is often the answer (`step+0`,
  `checksum`, some pairs); `step+1` must always be green.

## Running it

1. On a closed, flat, empty area with at least 30 m clear ahead and no gradient, set the `MazdaAcceptanceProbe` param.
   The banner reads "acceptance armed".
2. Engage openpilot (not stock cruise) and hold distance-plus for two seconds to take over the radar. The owner
   indicator must show openpilot.
3. Come to a stop and stay engaged. The banner reads "ACCEPTANCE ACTIVE" and the light flashes per test. Keep a foot
   over the brake; with the radar silenced the driver is the only fallback. One round of all 25 tests takes 9.8 s;
   about 16 rounds, 2.6 minutes, give each test all 16 values of L.
4. Press the gas or clear the param to end it, then score:
   `python3 tools/scripts/car/mazda_acceptance_scan.py --route /path/to/route`.

## Reading the scorer

- **Per test:** judged, dipped, cut, and the dip rate. A test cut short (standstill or ownership lost) isn't judged.
- **Step sweep:** one row, `+` where L+d mostly dipped and `.` where it stayed flat. Under `differs` it is all `+`
  but `+0`; under `e2e1` only `+1`; under `e2e7` `+1` to `+7`.
- **Pair send order:** from the panda's echoes. A pair reported out of order or split didn't test what its name says.
- **Control check:** `step+1` must dip every time, or nothing else can be trusted.
- **Model ranking:** the top five by log-likelihood, the observed rate against each top model's predicted probability
  per test, and the best fit in words with what it means for a race. A lead under 2 is not decisive: run more rounds.

## Limits

- **Timing resolution.** openpilot's loop gives 10 ms steps only; finer spacing would need the panda's firmware. The
  panda's echo timestamps are per USB batch, so they confirm order, not exact spacing.
- **Stationary only.** The probe gates on standstill and the slew limit was measured at a stop.
- **Live control, not a passive probe.** Once owned there is no radar fallback.
- **One car, one stop.** The twin is fitted to this PCM; its predictions for a moving car or another firmware are
  extrapolation.
- **Next step: races with an emulated radar.** A virtual radar stream at 50 Hz plus injected frames at chosen offsets,
  scored by the same twin, before trying any race strategy against the real radar.
