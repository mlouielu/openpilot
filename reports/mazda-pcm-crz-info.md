# How the Mazda's PCM takes a cruise command, and how stock+OP uses it

2022 CX-5. This is what the probe drives and the two stock+OP drives established about the PCM (the engine computer),
what is built on it, and how to run every tool. Each claim names the drive it comes from. Things not measured are
listed under [Limits](#limits), not assumed.

## In short

- The radar tells the PCM how hard to accelerate in `CRZ_INFO`, 50 times a second. The PCM says what it is acting on
  in `CRZ_EVENTS`.
- The PCM acts on a `CRZ_INFO` frame when **its checksum is right and its counter differs from the last frame it
  acted on**. It does not check who sent the frame or that the counter rises by one.
- It reads the newest frame from a one-frame buffer every 10 ms or less.
- So a copy of the radar's frame with the counter one further, sent soon after it, is taken, and the radar's own next
  frame is then a repeat and is dropped. That is stock+OP: the radar stays alive and openpilot sets the acceleration.
- On drive `00000060` the PCM followed openpilot's copy in 96.7% of the samples that could tell the two commands apart.
  A lost cycle means the radar's own command for 20 ms.

## The messages

All on bus 0, the PCM's side of the panda.

| Message | From | Rate | What matters in it |
| --- | --- | --- | --- |
| `CRZ_INFO` 0x21B | radar | 50 Hz | `ACCEL_CMD` (13 bits from bit 17, 1/1024 m/s², offset −4), `ACC_ACTIVE` (bit 33), `STOPPING` (bit 42), `STOPPING_2` (bit 52), `RESUME_UNLATCHING` (bit 54), counter (byte 6, low nibble), checksum (byte 7) |
| `CRZ_EVENTS` 0x21F | PCM | 50 Hz | `ACCEL_REQUEST` (13 bits from bit 32, 0.0009768 m/s², offset −4): the command the PCM acts on. `CRZ_SPEED`: the set speed |
| `CRZ_CTRL` 0x21C | radar | 50 Hz | `RADAR_HAS_LEAD`, the lead distance for the cluster, the distance setting |
| `CRZ_BTNS` 0x9D | wheel | 10 Hz | SET, RES, distance buttons |
| tracks 0x361 to 0x364 | radar | 10 Hz | one object each: distance, angle, relative speed |

The checksum is `crz_info_inverted_sum` in [mazdacan.py](../opendbc_repo/opendbc/car/mazda/mazdacan.py).

## The acceptance rule

Measured with the radar silenced and the car stopped, so every `CRZ_INFO` the PCM saw was one openpilot chose
(the acceptance probe, branch `mazda-acceptance-probe`). One frame per burst carried a −0.3 m/s² dip, and
`ACCEL_REQUEST` showed whether the PCM acted on it. About 19 trials each:

| Counter step from the last accepted frame | Accepted |
| --- | --- |
| +1 | 19 / 19 |
| +1 with a wrong checksum | 0 / 19 |
| 0 (a repeat) | 0 / 19 |
| −1 | 19 / 19 |
| −2 | 18 / 18 |
| +2 | 18 / 18 |

Drive `0000005d` then swept all 16 steps and sent pairs of frames:

- **Every step but 0 is accepted.** This rules out the two standard automotive counter checks (AUTOSAR E2E profile 1,
  step exactly +1, and profile 2, step 1 to 7).
- **Two frames sent back to back: the later one wins**, whatever its counter.
- **Two frames 10 ms apart: both are read, in order.**

The last two together mean a buffer that a newer frame overwrites, read every 10 ms or less. The model that fits best
out of 27 candidates is `latest10+differs` (or `latest5`), in
[mazda_pcm_twin.py](../tools/scripts/car/mazda_pcm_twin.py).

## The readback

`ACCEL_REQUEST` is how every result here is read, on the road too.

- **It follows the accepted command closely while moving.** With openpilot as the only sender (drive `0000005f`),
  99.7% of samples were within 0.01 m/s² of a command sent in the last 100 ms. The lag is 40 to 60 ms.
- **It is rate limited at a stop**, about 0.08 m/s² per 20 ms (4 m/s³), so it says little there.
- **`CRZ_EVENTS.ACCEL_CMD` is not an echo.** It is a coarse copy of `ACCEL_REQUEST`.

## Three ways to drive the car

| | Stock only | Stock+OP | openpilot owns the radar |
| --- | --- | --- | --- |
| Radar | alive | alive | silenced over UDS |
| Who sends `CRZ_INFO` | radar | radar, and openpilot's copy behind each frame | openpilot |
| Who sets the acceleration | radar | openpilot, the radar when it brakes hard | openpilot |
| Radar's collision braking | yes | yes, see [Limits](#limits) | no |
| Radar tracks for the lead | yes | yes | no, vision only |
| How to get it | setting | setting (default), engage MRCC | hold distance+ |

## Stock+OP, step by step

Code: [radar_shadow.py](../opendbc_repo/opendbc/car/mazda/radar_shadow.py), wired in
[carcontroller.py](../opendbc_repo/opendbc/car/mazda/carcontroller.py).

1. The driver engages the car's own MRCC. The radar sends `CRZ_INFO` with counter k.
2. openpilot receives it and sends a copy on bus 0: every bit the radar's, except counter k+1, openpilot's
   `ACCEL_CMD`, and the checksum. From Python the copy leaves 3 to 16 ms after the radar's frame.
3. The PCM reads the copy and acts on it.
4. 20 ms later the radar sends its next frame, also counter k+1. It is a repeat, so the PCM drops it.
5. openpilot copies that frame with counter k+2, and so on.

If a copy is late, the PCM has already read the radar's frame for that cycle, and that cycle is the radar's. If
openpilot stops sending, the radar's next frame is taken again. Nothing has to be handed back.

**No copy is sent** when stock cruise is not engaged, a pedal is pressed, the radar's frame carries a stop or unlatch
bit, the radar's command is outside openpilot's limits, or the checksum cannot be reproduced.

**No copy is sent during stock AEB either.** This is what the Tesla and Honda safety modes do: while the stock system
brakes for a collision, openpilot sends no longitudinal command and the stock one goes through. Here that only takes
stopping the copies, and the radar's next frame is taken 20 ms later. The signal is an assumption:
`CAM_PEDESTRIAN.AEB_NOT_ENGAGED` (0x25D, from the camera) at 0. It read 1 in every one of about 104,000 frames over
seven drives (4a to 60), none of which had an AEB event, so what it does in one has never been seen. If the bit means
something else and sits at 0, stock+OP sends nothing and the car drives on stock cruise. It is not wired to openpilot's
stock AEB alert, which would stay on screen in that case.

**What goes in the copy:**

| Situation | Command | Basis |
| --- | --- | --- |
| Normal | openpilot's plan | |
| Radar asks below −1.5 m/s², until it is back above −1.0 | the lower of the two | selector control (Åström & Hägglund 2006), hysteresis (Liberzon 2003), collision mitigation over ACC (ISO 22839, UN R152) |
| Standstill, radar braking (below its relaxed raw −1) | the lower of the two | openpilot can hold a stop, not launch against the radar |
| Standstill, radar not braking, plan asks to go for 0.2 s | launch as when openpilot owns the radar: one `RESUME_UNLATCHING` pulse if the body holds, then a ramp up | the radar's own release, see below |
| First copy, and after the radar had priority | starts from the radar's command, rises at most at the jerk limit | bumpless transfer (Hanus, Kinnaert & Henrotte 1987) |

The −1.5 and −1.0 thresholds are a heuristic. They are the values the simulation ran with, not derived ones.

**Launching from a stop.** About 4.5 s into a stop the body takes the hold (`EPB.HOLD_STATE` 3), the radar drops its
stop bits, relaxes `ACCEL_CMD` to raw −1 and waits for the driver: it launches on the gas or RES only, with a 0.12 to
0.18 s `RESUME_UNLATCHING` pulse (drive 61 at 215.6 and 418.9 s, drive 62 at 391.9 s). With the low select on that
relaxed command the copy could never launch: in drive 61 at 214 and 711 s the lead pulled away, the plan asked +0.4 to
+0.85 and the copy stayed at 0 until the gas. Now the copy runs the launch of
[longcontrol.py](../opendbc_repo/opendbc/car/mazda/longcontrol.py), the one used when openpilot owns the radar. While
the radar's frames carry stop bits (the first seconds of a stop it holds itself) there is still no copy, and no launch.

**Timing, from the twin** (`latest10+differs`, a 1 s radar brake to −3.0 while openpilot wants +0.3):

| Copy leaves after | openpilot holds the command | Radar's full brake reached |
| --- | --- | --- |
| 0.5 ms (from the panda) | 100% | yes |
| 3 ms | 100% | yes |
| 8 ms | 100% | yes |
| 12 ms | 84% | yes |
| 16 ms | 45% | yes |

**Where the copy's delay comes from, and the poll alignment** (branch `pandad-can-align`, road-untested, C++ not yet
compiled). The radar's frame reaches openpilot in four steps: the panda queues it, `pandad` fetches the queue once per
10 ms tick, publishes the batch as one `can` message, and `card` wakes on it and sends the copy in the same step. The
fetch is the large, variable part: a frame that lands just after a poll waits almost 10 ms. The log's CAN times are one
per batch, so they cannot show this delay.

With `CanAlignFrame` set (`card` sets "539 0 20" for a Mazda with openpilot longitudinal), `pandad` moves its tick to
land just after each radar frame, and polls again every 0.3 ms when it comes too soon
([can_align.h](../openpilot/selfdrive/pandad/can_align.h)). In a simulation of the loop, with a read of the panda
taking 0.7 ms, the frame is with openpilot 1.0 ms after it arrives (1.4 ms worst), against 5 ms and 10 ms unaligned.
The number of `can` messages does not change. Every 10 s `pandad` logs a line starting `can align:` with how many
frames it saw in the first poll, by a retry, and missed.

The first version made things worse (drives 6e and 6f, 2026-12-16). It timed the frame from the end of a read, and a
read takes 0.6 to 0.9 ms on the comma four, so each aligned poll came about 0.5 ms later than the last. The polls swept
through the radar's whole period about three times a second, `pandad` ran at 97.5 Hz, and the copy was late in a burst
several times a second: 26 and 11 brake-drop cycles in those two drives, against 2 and 3 in drives 61 and 62. The log
lines said `locked` with nearly every frame in the first poll, which is what a sweep looks like. Times are now taken
at the start of a read, and the test runs read times of 0.15, 0.7 and 1.2 ms and checks the tick rate. Not yet driven.

On screen, stock+OP's status is two lines: `stock+OP` (or `radar brake`), and under it the share of cycles the PCM
followed the copy with `sync` or `no sync`, green when both are good and red for a share under 80% or no sync.
`sync` is `pandad`'s own judgement each second (`PandaState.canAlign`): every frame seen, 3 to 60% of them caught by
a retry, and the ticks within 1% of 100 Hz. It is not the lock: the first version stayed locked while sweeping, with
no retries and slow ticks. The limits are heuristics from the simulation.

**The second-order alignment** (2026-12-16, after routes 74 and 75). Route 74 booted with the device clock at a wrong
date, and while it was being corrected the frames of every ECU, the radar's included, came up to 1.5% faster or slower
on that clock. The tracker assumed exactly 20 ms, so each frame landed up to 0.3 ms off its prediction, and when that
pointed early the 0.25 ms early step couldn't keep up. Now:

- the period is fitted, a least-squares line through the frames caught by a retry over the last 2 s;
- after a run of frames found waiting the early step doubles, up to 2 ms, so retries keep catching frames to fit;
- a sighting more than 2 ms after its predicted time is taken as a held-up poll and ignored for timing and the fit;
- sync no longer judges the tick rate, which a stall tripped while the polls stayed held;
- the retries wait 3 ms, past the gear's largest step plus a slow read;
- the log line gives the fitted period, the held-up sightings and the reads' mean and longest time.

Simulated over 200 random 60 s time series (clock errors to 2%, stalls, radar outages): no frame waited over 7 ms
outside stalls and outages, against 299 late in a replay of route 74's clock with the old tracker. A sensitivity sweep
set the outlier threshold, the due timeout and the gear's run; both thresholds rest on a read taking about 1 ms at
most, which the log line now checks. The sync check's retry share can't tell a hold within 2 ms from one within 5;
measured arrival times (the panda timestamping the frame) would. `pandad` itself stalled once in about 170 minutes of
driving over 16 routes, more at start-up. Not compiled or driven yet.

## What drive 60 showed

`00000060--229d47376c`, 696 s, stock+OP armed throughout, 16,265 copies in 325 s of stock+OP.

- **The PCM followed openpilot in 96.7%** of the moving samples that tell the two commands apart (14,980 openpilot, 519
  radar, 443 fit both, 266 fit neither).
- **97.7% of copies** still had the latest radar frame's counter + 1 as they went out.
- **The worst stretches** were 87% (453 to 466 s), 91% (20 to 24 s) and 94% (77 to 145 s).
- **openpilot overrode the radar.** Approaching a stop the radar asked for +1.0 to +1.9 m/s² while the car followed
  openpilot's braking, and a full stop was held at 343 s.
- **Radar priority never triggered.** The radar never asked below −1.5 m/s².
- **The stops that needed the driver's brake were the planner's**, not the PCM's. The plan braked late (at 309.5 s
  it held −0.3 for 4 s while a stop needed −0.7 to −1.3). The PCM did what the copy asked.

## Limits

- **Where the radar's emergency braking travels is not known.** If it is `CRZ_INFO.ACCEL_CMD`, the priority rule passes
  it. If it is another message, stock+OP does not touch it. Neither has been seen on the road.
- **The stock AEB signal is assumed, not confirmed.** See above. Nothing on screen says that stock+OP yielded to it:
  the `stock+OP` line just goes away.
- **The priority rule is untested on the road.** It is tested in unit tests and the twin only.
- **About 1 to 5% of cycles go to the radar, and one can drop the brakes for half a second.** When openpilot brakes
  for something the radar does not see, the radar's command is an acceleration. One such frame taken by the PCM and
  the car's brake signal goes off 0.34 s later and deceleration falls to about zero before it rebuilds: drive 61 at
  192.88 s (copy −1.54, radar +1.17, deceleration −1.37 to −0.01) and 638.29 s, drive 62 at 140.57, 250.86 and
  252.40 s, drive 60 at 462.9 to 465.6 s. Five times in 24 minutes of drives 61 and 62, each during a stop without a
  lead. Not fixed. From Python the copy leaves about 10 ms behind the radar's frame, at the edge of what the PCM's
  read catches; from the panda it would be about 0.5 ms.
- **The launch from a stop is untested on the road.** Whether the PCM takes the release pulse from a copy while the
  radar's own frames carry none is not known.
- **The radar's gentle slowing is overridden.** If the radar sees a car that openpilot's camera does not, openpilot
  keeps its own plan until the radar asks below −1.5 m/s². Use stock only in bad visibility.
- **`no SBS` only knows the setting.** It reads `CAM_SETTINGS.SBS_SCBC`, which was 2 (on) in every frame of seven
  drives. That 1 means off is from the DBC and has not been seen. A camera or radar fault that disables SBS is not
  detected: no signal for it is known, and only the car's own cluster shows it. A short drive with SBS switched off,
  and one with the camera covered, would settle both.
- **The panda does not enforce any of this.** The arbitration is in Python.
- **The track scaling is unverified** against a moving drive, and two of six track messages are not decoded.
- **The car-level tests have not been run** where this was written (see below).

## Running it

### On the car

- **Setting:** Settings, Driving, "stock ACC": `stock only` or `stock+OP`. Default stock+OP. It is read once a second,
  so it also works while driving. The param is `MazdaStockAccMode` (0 or 1).
- **Use:** engage the car's cruise with SET as usual. openpilot must be engaged too. Pressing a pedal stops the copies.
- **RES while engaged:** once for a glide, twice quickly for a stop, again to cancel, as when openpilot owns the radar.
  RES while stock cruise is engaged does not change the set speed (drives 5f and 60).
- **Top right of the screen:**

| Label | Meaning |
| --- | --- |
| `model · lead` and similar | the mode and the layer setting the plan. Tap to cycle pull, blend, model |
| `plan late`, `plan std`, ... | plan brake mode. Tap to step it |
| `stock+OP` (cyan) | copies are going out and the PCM follows them |
| `stock+OP 63%` (red) | the PCM followed openpilot in under 80% of the last second |
| `radar brake` (amber) | the radar is braking hard and has priority |
| `no SBS` (red) | the car's collision braking (SBS) is switched off in its settings, so stock+OP has none behind it. A warning only: the copies go on |
| `glide 12 s`, `stop` | the RES hint |

No `stock+OP` line means no copy is going out: the car's own cruise is driving, or nothing is engaged.

### Tests

```sh
# opendbc: the copy, the arbitration, the ownership reading, the track slots, and the car-level tests
cd opendbc_repo
pytest opendbc/car/mazda/tests opendbc/car/tests/test_car_interfaces.py

# openpilot: the hint and the setting, the twin, the scan
cd ..
pytest openpilot/selfdrive/car/tests/test_mazda_long.py tools/scripts/car/test_mazda_pcm_twin.py \
       tools/scripts/car/test_mazda_stock_op_scan.py
```

Run where this was written (a sandbox in which capnp cannot start): `test_radar_shadow.py`, `test_radar_tracks.py`,
the twin, the scan, and `test_mazda_long.py` of openpilot with the car structs stubbed. Not run there: opendbc's
`test_mazda_long.py` (the car-level classes `TestRadarShadow` and `TestRadarInterface`) and `test_car_interfaces.py`.
Five twin tests skip on this branch because they need the acceptance probe.

### The twin

```sh
python tools/scripts/car/mazda_pcm_twin.py
```

Prints the timing table above: the race against a live radar with the car's own arbitration, for five copy delays.
`simulate_race` in the file takes any radar trace, plan, model and delay.

### A drive's log

```sh
tools/scripts/car/mazda_stock_op_scan.py --route /path/to/00000060--229d47376c
tools/scripts/car/mazda_stock_op_scan.py --route /path/to/00000060--229d47376c --trace 300 311
```

`--route` takes a route name, a local route prefix with its segment folders beside it, a segment folder, or one rlog.
It prints openpilot's share for the drive and for each stock+OP period, and how each period ended. `--trace` adds one
row per half second between two times. For drive 60:

```
16265 copies in 18 periods, 325 s of stock+OP
the PCM followed openpilot in 97% of the moving samples that tell the two apart
  (op 14980, radar 519, both 443, neither 266)
copies with the latest radar frame's counter + 1 as they went out: 97.7%

  start     end   m/s at start, end   PCM op   op/radar/both/neither   ended with
   77.6   144.7    13.1   13.3          94%   3133/192/15/15          the brake
  210.6   309.5     1.9    8.0          96%   4285/194/327/139        the brake
  453.2   465.7     3.3    3.2          87%   487/76/31/34            the brake

      t    m/s    copy   radar  request   op/radar/both/neither in the 0.5 s before
  305.5  14.79   -1.50    0.61    -1.50   25/0/0/0
  309.0   8.99   -1.75    1.28    -1.74   25/0/0/0
  309.5   8.00   -1.82    1.37     1.36   24/1/0/0
```

The analysis was checked against drive 60 and gives the numbers above. The log loading (`LogReader`) could not be run in
the sandbox, so the first real run is the check of that part.

### The acceptance probe

The probe that measured the rule, its scorer `mazda_acceptance_scan.py` and their report are on the branch
`mazda-acceptance-probe` (opendbc and openpilot). They are not needed to drive stock+OP.
