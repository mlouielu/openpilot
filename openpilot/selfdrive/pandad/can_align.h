#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <utility>

// Lines pandad's poll of the panda up with one periodic CAN frame, so that frame reaches openpilot within a fraction
// of a millisecond of arriving, not up to a whole poll interval later.
//
// pandad asks the panda for frames once per tick (10 ms). A frame that arrives just after a poll waits in the panda
// for the next one, and a car port that must answer a frame quickly has lost most of its time before it has seen it.
// The panda gives no arrival times, so the frame's phase is tracked from which poll it turns up in:
//
// - Seen in the tick's first poll: it arrived some unknown time before. The next aligned poll is planned EARLY_STEP
//   sooner. This is the early-late gate of a bang-bang phase detector (Alexander 1975, "Clock recovery from random
//   binary signals"): only the sign of the error is known, and each sighting steps against it.
// - Not there yet at an aligned poll: pandad polls again RETRY_GAP later, until it comes. The poll that had it is the
//   late side of the gate, and the next aligned poll is planned one period after it.
//
// The period is the frame's on pandad's clock, which isn't the nominal one when that clock runs off: drive 74's ran
// up to 1.5% off for minutes after booting with a wrong date, and a fixed 20 ms then put every frame 0.3 ms off its
// prediction. So the period is fitted: a least-squares line through the frames caught by a retry over the last
// FIT_WINDOW, frame number against time. That makes the loop second order (Gardner, Phaselock Techniques, 3rd ed.
// 2005): it follows a steady rate error with no lasting phase error, as clock-sync servos estimate frequency from a
// window of timestamps (Mills, NTP; Moon, Skelly & Towsley, INFOCOM 1999). In TTCAN (ISO 11898-4) and FlexRay, nodes
// likewise correct both offset and rate against a periodic reference on the bus. A fit outside RATE_MAX is clamped
// there and marks the clock as off by more than is followed.
//
// The fit only learns from frames a retry catches, and a clock running fast puts every frame earlier than predicted
// by more than EARLY_STEP: the poll never gets ahead of it and no retry ever catches one. So after 2 * GEAR_RUN frames
// in a row found waiting the early step doubles, and again every GEAR_RUN more, up to GEAR_MAX times: gear shifting,
// the acquisition aid of a loop that's outrun (Gardner). The poll gets ahead, retries catch frames, the fit learns the
// period, and with the drift gone the run of waiting frames ends and the step is EARLY_STEP again.
//
// A poll held up (pandad stalled, a slow read) finds the frame late, and taken as its time it would plan the next poll
// that late and bend the fit. So a sighting more than OUTLIER_TOL after the arrival predicted says nothing about when
// the frame came: the predicted timing is kept, the frame is numbered where it was predicted, and it stays out of the
// fit. OUTLIER_RUN of them in a row and the frame really has moved, and it's taken. A sync that lands at an
// implausible time is likewise ignored by cFS's scheduler rather than let pull the schedule. The drives stall rarely
// (once in about 170 minutes of driving, more at start-up), so this is insurance.
//
// All times are when a poll started. A read of the panda takes most of a millisecond on the comma four, and timing
// from its end walked every aligned poll that much later than the last: the polls swept through the frame's whole
// period three times a second, at 97.5 ticks a second (drives 6e and 6f).
//
// So the poll hovers at the frame's arrival: caught at once, or one read later by a retry. A frame
// that isn't there DUE_TIMEOUT after it was due is a miss; MAX_MISSES in a row and the lock is dropped, and with it the
// retries and the fitted period, until the frame is seen again. Nothing here adds or drops a tick: only the ticks'
// phase moves, by up to half a tick once while locking on and by about EARLY_STEP after.
//
// Whether the polls are held there is judged once a second (judge), and not from the lock: the first version said
// locked through two drives while its polls swept. Held at the arrival, the early steps run into it every few frames
// and a retry catches it (4 to 19 of 50 frames in the simulation, by how long a read takes); sweeping, no frame ever
// needs one. So: in sync while every frame was seen, SYNC_RETRIES_MIN to SYNC_RETRIES_MAX of them by a retry, and the
// fitted period within RATE_MAX. The ticks' rate isn't judged: a stall costs a whole tick while the polls stay held,
// and that said no sync for nothing, while a sweep already shows as no retries and a clock beyond what's followed as
// a pinned fit. The retry share is a weak test of how close the polls are held: it can't tell a hold within 2 ms from
// one within 5, and a poll timed late by a whole read (the first version's fault) with reads over a millisecond held
// at 4% retries while frames waited up to 10 ms. Measured arrival times would settle it.
//
// The frame's period must be a whole number of ticks. Derived: MAX_MISSES (twice the radar's longest gap seen, 106
// ms), DUE_TIMEOUT (the gear's largest step, 2 ms, plus a slow read: a poll that far early must still wait the frame
// out; in the sensitivity sweep 2.25 ms and less let frames go late), FIT_WINDOW (precise to about 0.01% from catches good to 0.3 ms, and follows a clock change within a second).
// From the simulation: FIT_MIN, the SYNC_ limits, GEAR_RUN (a sensitivity sweep over 200 random time series: 3 held
// a 2% fast clock to 2.4 ms, 5 or more let frames go late), OUTLIER_TOL (a normal catch lands up to a slow read, about
// 1.15 ms, plus RETRY_GAP after the arrival: 1.25 ms and less let frames go late), OUTLIER_RUN (a stall up to 25 ms can
// hold up two frames: 2 let frames go late). Heuristics: EARLY_STEP, MARGIN, RETRY_GAP, RETRY_FROM,
// RATE_MAX (twice the worst seen), GEAR_MAX (a step about a read and a retry gap long, enough for drift
// up to 10% before the fit takes over)
class CanAlign {
public:
  static constexpr double EARLY_STEP = 0.25e-3;  // s
  static constexpr double MARGIN = 0.2e-3;       // s, the aligned poll is planned this long after the arrival expected
  static constexpr double RETRY_GAP = 0.3e-3;    // s, from the end of a poll to the next while the frame is due
  static constexpr double RETRY_FROM = 0.5e-3;   // s, before the arrival expected: a poll from here on waits for it
  static constexpr double DUE_TIMEOUT = 3e-3;    // s, after the arrival expected
  static constexpr int MAX_MISSES = 10;
  static constexpr double FIT_WINDOW = 2.;  // s of catches the period is fitted over
  static constexpr int FIT_MIN = 5;         // catches before a fit
  static constexpr double RATE_MAX = 0.03;  // the fitted period is kept within this of the nominal one
  static constexpr int GEAR_RUN = 3;        // frames found waiting in a row, see above
  static constexpr int GEAR_MAX = 8;        // times EARLY_STEP at most
  static constexpr double OUTLIER_TOL = 2e-3;  // s past the arrival predicted: a held-up poll, see above
  static constexpr int OUTLIER_RUN = 3;        // in a row, and it's taken
  static constexpr double SYNC_RETRIES_MIN = 0.03;  // of the frames seen
  static constexpr double SYNC_RETRIES_MAX = 0.6;

  enum State { OFF = 0, NO_SYNC = 1, SYNC = 2 };  // as cereal's PandaState.CanAlign

  struct Stats {
    int seen = 0;       // sightings
    int first = 0;      // in a tick's first poll
    int bracketed = 0;  // by a retry
    int missed = 0;
    int rejected = 0;   // sightings taken as a held-up poll's
    double wait = 0.;   // s, summed over the bracketed ones: from the poll before to the poll that had it
    int reads = 0;      // of the panda, and how long they took (s): OUTLIER_TOL and DUE_TIMEOUT assume ~1 ms at most
    double read_sum = 0.;
    double read_max = 0.;
  };

  explicit CanAlign(double tick) : tick_(tick) {}

  // spec: "address bus period_ms", empty for none. False for a spec that can't be aligned to
  bool configure(const std::string &spec) {
    if (spec == spec_) return enabled_ || spec.empty();
    spec_ = spec;
    enabled_ = locked_ = synced_ = false;
    judged_ = {};
    retries_ = misses_ = firsts_ = outliers_ = 0;
    long address = 0, bus = 0;
    double period_ms = 0.;
    if (sscanf(spec.c_str(), "%ld %ld %lf", &address, &bus, &period_ms) != 3) return spec.empty();
    double ticks = period_ms * 1e-3 / tick_;
    if (ticks < 1 - 1e-6 || std::abs(ticks - std::round(ticks)) > 1e-6) return false;
    address_ = address;
    bus_ = bus;
    period_ = std::round(ticks) * tick_;
    reset_rate();
    enabled_ = true;
    return true;
  }

  bool enabled() const { return enabled_; }
  bool locked() const { return locked_; }
  bool matches(long address, long src) const { return enabled_ && address == address_ && src == bus_; }
  double period() const { return period_est_; }  // s, the frame's period on this clock as fitted

  // A read of the panda took s
  void read_took(double s) {
    if (!enabled_) return;
    stats.reads++;
    stats.read_sum += s;
    stats.read_max = std::max(stats.read_max, s);
  }

  // A poll of the panda that started at now (s) is done. seen: the frame was in what it returned
  void polled(double now, bool seen) {
    if (!enabled_) return;
    if (seen) {
      stats.seen++;
      judged_.seen++;
      if (locked_ && now > expect_ + MARGIN + OUTLIER_TOL) {
        if (++outliers_ < OUTLIER_RUN) {
          stats.rejected++;
          double predicted = expect_ + MARGIN;
          if (have_seen_) {
            // numbered from where it was predicted: from the held-up poll, the rounding counts a frame too many
            frame_ += std::max(1L, std::lround((predicted - last_seen_) / period_est_));
            last_seen_ = predicted;
          }
          expect_ += period_est_;
          retries_ = misses_ = 0;
          last_poll_ = now;
          return;
        }
      } else {
        outliers_ = 0;
      }
      bool bracketed = retries_ > 0 && now - last_poll_ < DUE_TIMEOUT;
      if (have_seen_ && locked_) {
        frame_ += std::max(1L, std::lround((now - last_seen_) / period_est_));
      } else {
        reset_rate();
      }
      last_seen_ = now;
      have_seen_ = true;
      if (bracketed) {
        catches_.emplace_back(frame_, now);
        while (!catches_.empty() && now - catches_.front().second > FIT_WINDOW) catches_.pop_front();
        if (catches_.size() >= static_cast<size_t>(FIT_MIN)) fit();
        expect_ = now - MARGIN + period_est_;
        stats.bracketed++;
        judged_.bracketed++;
        stats.wait += now - last_poll_;
        firsts_ = 0;
      } else {
        int gear = 1;
        if (++firsts_ >= 2 * GEAR_RUN) gear = std::min(1 << std::min((firsts_ - GEAR_RUN) / GEAR_RUN, 30), GEAR_MAX);
        expect_ = now - MARGIN - EARLY_STEP * gear + period_est_;
        stats.first++;
      }
      locked_ = true;
      retries_ = misses_ = 0;
    } else if (locked_ && now >= expect_ - RETRY_FROM) {
      if (now > expect_ + DUE_TIMEOUT) {
        stats.missed++;
        judged_.missed++;
        retries_ = 0;
        expect_ += period_est_ * std::max(1., std::ceil((now - DUE_TIMEOUT - expect_) / period_est_));
        if (++misses_ >= MAX_MISSES) {
          locked_ = false;
          reset_rate();
        }
      } else {
        retries_++;
      }
    }
    last_poll_ = now;
  }

  // After polled(): poll again in RETRY_GAP, before anything else is done with this tick
  bool waiting(double now) const {
    return enabled_ && locked_ && retries_ > 0 && now <= expect_ + DUE_TIMEOUT;
  }

  // How far to move the tick planned at next_tick (s), and every tick after it. Positive is later
  double shift(double next_tick) const {
    if (!(enabled_ && locked_)) return 0.;
    return std::remainder(expect_ + MARGIN - next_tick, tick_);
  }

  // Once about a second, the last call elapsed (s) ago: whether the polls were held at the frame's arrival since
  void judge(double elapsed) {
    const Stats w = judged_;
    judged_ = {};
    if (!enabled_) return;
    double expected = elapsed / period_est_;
    synced_ = locked_ && w.missed == 0 && w.seen >= 0.9 * expected - 1 && w.seen <= 1.1 * expected + 1 &&
              w.bracketed >= SYNC_RETRIES_MIN * w.seen && w.bracketed <= SYNC_RETRIES_MAX * w.seen && !pinned_;
  }

  State state() const { return !enabled_ ? OFF : (synced_ ? SYNC : NO_SYNC); }

  Stats stats;  // the caller's to read and clear

private:
  void reset_rate() {
    period_est_ = period_;
    frame_ = 0;
    have_seen_ = false;
    pinned_ = false;
    catches_.clear();
  }

  // the period: the slope of a least-squares line through the catches, frame number against time
  void fit() {
    double n = catches_.size(), mf = 0., mt = 0.;
    for (const auto &c : catches_) {
      mf += c.first;
      mt += c.second;
    }
    mf /= n;
    mt /= n;
    double sff = 0., sft = 0.;
    for (const auto &c : catches_) {
      sff += (c.first - mf) * (c.first - mf);
      sft += (c.first - mf) * (c.second - mt);
    }
    if (sff <= 0.) return;
    double slope = sft / sff, lo = period_ * (1 - RATE_MAX), hi = period_ * (1 + RATE_MAX);
    pinned_ = !(lo < slope && slope < hi);
    period_est_ = std::clamp(slope, lo, hi);
  }

  const double tick_;
  std::string spec_;
  bool enabled_ = false;
  long address_ = 0;
  long bus_ = 0;
  double period_ = 0.;      // nominal

  bool locked_ = false;
  bool synced_ = false;
  Stats judged_;        // since the last judge
  double expect_ = 0.;  // MARGIN before the next aligned poll is to start
  double last_poll_ = 0.;
  int retries_ = 0;     // polls since the frame was due that didn't have it
  int misses_ = 0;
  int firsts_ = 0;      // frames in a row found waiting at the tick's first poll
  int outliers_ = 0;    // sightings in a row past OUTLIER_TOL

  double period_est_ = 0.;  // fitted
  bool pinned_ = false;     // the fit was outside RATE_MAX
  long frame_ = 0;          // frames since the lock, counted at period_est_
  double last_seen_ = 0.;
  bool have_seen_ = false;
  std::deque<std::pair<long, double>> catches_;  // (frame, time) of the frames caught by a retry
};
