# Drive Score

Scores how safely and smoothly a route was driven, from its logs. Each event is credited to whoever was in control: `human`, `openpilot`, or `stock ACC` (cruise on with car longitudinal), so mixed drives are scored per driver.

```sh
tools/drive_score/drive_score.py '<dongle>|<route>'            # whole route, rlogs (falls back to qlogs)
tools/drive_score/drive_score.py '<dongle>|<route>/2:6'        # segments 2-5
tools/drive_score/drive_score.py '<dongle>|<route>' --all --json out.json

# local logs: files, segment directories, or every local segment of a route
tools/drive_score/drive_score.py /data/media/0/realdata/0000000b--9ff6d3db7d
tools/drive_score/drive_score.py realdata/0000000b--9ff6d3db7d--3 realdata/0000000b--9ff6d3db7d--4
tools/drive_score/drive_score.py ~/logs/rlog.zst

# pool many drives: a whole realdata folder, or several routes
tools/drive_score/drive_score.py /data/media/0/realdata
tools/drive_score/drive_score.py realdata/0000000b--9ff6d3db7d realdata/0000000c--3878ae2489
```

Directories can be one segment, a route's segments ('<route>--<n>/' or numbered '<route>/<n>/' folders), or log files side by side ('<route>--<n>--rlog.zst'); for each segment the rlog is used if there is one, otherwise the qlog. Several routes are pooled. Each route is analysed on its own, because log times restart with every drive, and then all events and following-distance samples are combined into one report. The report includes a per-route score table and shows the route next to each listed event. A route that can't be read is skipped with a warning.

## In replay

Write the results to JSON and pass the file to replay. A score bar appears under the alerts, with one letter per event (`T` turn, `C` curve, `L` lane change, `S` stop, `!` close call) colored green ≥ 70, yellow ≥ 40 and red below. Press `n` to jump to the next event or `b` to jump to the next one scoring under 70; the event's details are printed in the log. A pooled file works too: replay shows only the events of the route being played.

```sh
tools/drive_score/drive_score.py /data/media/0/realdata --json score.json
tools/replay/replay '<dongle>|0000000b--9ff6d3db7d' --score score.json
```

## Indicators

| category | detection | metrics (good → bad) |
|---|---|---|
| Following distance | lead car present above 5 m/s | time headway, 2.0 → 0.8 s; % time under 1 s / 2 s; gap in m; close calls with TTC < 3 s |
| City turns | heading change ≥ 60° at mean speed < 40 km/h | peak lateral accel 2.0 → 3.5 m/s², lateral jerk 1.5 → 4.0 m/s³, longitudinal jerk mid-turn 1.5 → 4.0 m/s³ |
| Curves | other heading changes ≥ 30° | lateral accel 1.5 → 3.0, lateral jerk 1.0 → 3.0, longitudinal jerk 1.0 → 3.0 |
| Lane changes | the lane centre shifts ≥ 2 m within 1 s (the model relabels its lines as you cross one) above 43 km/h with no turn; or blinker use above 43 km/h with no crossing seen | lateral accel above the road's curvature 0.8 → 2.0, lateral jerk 1.0 → 3.0, blinker before crossing 2.0 → 0 s (no blinker = 0; not graded when found by the blinker) |
| Stops (full and rolling) | slowing below 11 km/h after ≥ 5 m/s, ending at standstill or where braking eases off at the bottom of a glide | peak decel 2.0 → 4.0 m/s², decel in the last 0.5 s 0.8 → 2.5, jerk around the end 2.0 → 6.0 m/s³ |

Every table is split into **city**, **highway** and **combined** rows. A moment counts as highway when the average speed over the surrounding minute is above 72 km/h (45 mph), so a slowdown on the highway stays highway and a quick burst of speed in town stays city. Each event takes the road type of most of its duration. A highway traffic jam slow enough to bring that average under 72 km/h counts as city.

Each metric is graded 100 at "good" and 0 at "bad", linear between; an event scores the mean of its grades, and the overall score is the mean of the categories. Thresholds live in `LIMITS` at the top of the script.

## Signals

- Lateral acceleration is `vEgo × yaw rate`, with yaw rate from `deviceMotion` (IMU-backed pose). It's less sensitive to device mounting angle and gravity on banked roads than the raw `accelerationDevice.y`. Without `deviceMotion` (e.g. qlogs) it falls back to a kinematic bicycle model on steering angle.
- Longitudinal acceleration is `carState.aEgo`, and jerk is its derivative after 0.3 s smoothing.
- Following distance uses `radarState.leadOne`, which radarless cars fill from the vision model.
- Lane changes use the lane lines from `drivingModelData` (in qlogs too), or `modelV2` in older logs. The report lists how many candidates came from lane lines vs the blinker, and why any were rejected.
- Times in the event lists are seconds from the first segment loaded.
