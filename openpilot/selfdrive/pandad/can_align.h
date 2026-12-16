#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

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
//   late side of the gate, and the next aligned poll is planned one period after it: a first-order phase-locked loop
//   (Gardner, Phaselock Techniques, 3rd ed. 2005).
//
// All times are when a poll started. A read of the panda takes most of a millisecond on the comma four, and timing
// from its end walked every aligned poll that much later than the last: the polls swept through the frame's whole
// period three times a second, at 97.5 ticks a second (drives 6e and 6f).
//
// So the poll hovers at the frame's arrival: caught at once, or one read later by a retry. A frame
// that isn't there DUE_TIMEOUT after it was due is a miss; MAX_MISSES in a row and the lock is dropped, and with it the
// retries, until the frame is seen again. Nothing here adds or drops a tick: only the ticks' phase moves, by up to
// half a tick once while locking on and by about EARLY_STEP after.
//
// Whether the polls are held there is judged once a second (judge), and not from the lock: the first version said
// locked through two drives while its polls swept. Held at the arrival, the early steps run into it every few frames
// and a retry catches it (4 to 19 of 50 frames in the simulation, by how long a read takes); sweeping, no frame ever
// needs one, and the ticks run slow. So: in sync while every frame was seen, SYNC_RETRIES_MIN to SYNC_RETRIES_MAX of
// them by a retry, and the ticks within SYNC_RATE_TOL of their rate.
//
// The frame's period must be a whole number of ticks. Heuristics: the SYNC_ limits, EARLY_STEP, MARGIN, RETRY_GAP,
// RETRY_FROM, DUE_TIMEOUT and MAX_MISSES
class CanAlign {
public:
  static constexpr double EARLY_STEP = 0.25e-3;  // s
  static constexpr double MARGIN = 0.2e-3;       // s, the aligned poll is planned this long after the arrival expected
  static constexpr double RETRY_GAP = 0.3e-3;    // s, from the end of a poll to the next while the frame is due
  static constexpr double RETRY_FROM = 0.5e-3;   // s, before the arrival expected: a poll from here on waits for it
  static constexpr double DUE_TIMEOUT = 2.5e-3;      // s, after the arrival expected
  static constexpr int MAX_MISSES = 10;
  static constexpr double SYNC_RETRIES_MIN = 0.03;  // of the frames seen
  static constexpr double SYNC_RETRIES_MAX = 0.6;
  static constexpr double SYNC_RATE_TOL = 0.01;     // of the ticks' rate

  enum State { OFF = 0, NO_SYNC = 1, SYNC = 2 };  // as cereal's PandaState.CanAlign

  struct Stats {
    int seen = 0;       // sightings
    int first = 0;      // in a tick's first poll
    int bracketed = 0;  // by a retry
    int missed = 0;
    double wait = 0.;   // s, summed over the bracketed ones: from the poll before to the poll that had it
  };

  explicit CanAlign(double tick) : tick_(tick) {}

  // spec: "address bus period_ms", empty for none. False for a spec that can't be aligned to
  bool configure(const std::string &spec) {
    if (spec == spec_) return enabled_ || spec.empty();
    spec_ = spec;
    enabled_ = locked_ = synced_ = false;
    judged_ = {};
    retries_ = misses_ = 0;
    long address = 0, bus = 0;
    double period_ms = 0.;
    if (sscanf(spec.c_str(), "%ld %ld %lf", &address, &bus, &period_ms) != 3) return spec.empty();
    double ticks = period_ms * 1e-3 / tick_;
    if (ticks < 1 - 1e-6 || std::abs(ticks - std::round(ticks)) > 1e-6) return false;
    address_ = address;
    bus_ = bus;
    period_ = std::round(ticks) * tick_;
    enabled_ = true;
    return true;
  }

  bool enabled() const { return enabled_; }
  bool locked() const { return locked_; }
  bool matches(long address, long src) const { return enabled_ && address == address_ && src == bus_; }

  // A poll of the panda that started at now (s) is done. seen: the frame was in what it returned
  void polled(double now, bool seen) {
    if (!enabled_) return;
    if (seen) {
      stats.seen++;
      judged_.seen++;
      if (retries_ > 0 && now - last_poll_ < DUE_TIMEOUT) {
        expect_ = now - MARGIN + period_;
        stats.bracketed++;
        judged_.bracketed++;
        stats.wait += now - last_poll_;
      } else {
        expect_ = now - MARGIN - EARLY_STEP + period_;
        stats.first++;
      }
      locked_ = true;
      retries_ = misses_ = 0;
    } else if (locked_ && now >= expect_ - RETRY_FROM) {
      if (now > expect_ + DUE_TIMEOUT) {
        stats.missed++;
        judged_.missed++;
        retries_ = 0;
        expect_ += period_ * std::max(1., std::ceil((now - DUE_TIMEOUT - expect_) / period_));
        if (++misses_ >= MAX_MISSES) locked_ = false;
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

  // Once every ticks ticks, which took elapsed (s): whether the polls were held at the frame's arrival through them
  void judge(double elapsed, int ticks) {
    const Stats w = judged_;
    judged_ = {};
    if (!enabled_) return;
    double expected = elapsed / period_;
    synced_ = locked_ && w.missed == 0 && w.seen >= 0.9 * expected - 1 && w.seen <= 1.1 * expected + 1 &&
              w.bracketed >= SYNC_RETRIES_MIN * w.seen && w.bracketed <= SYNC_RETRIES_MAX * w.seen &&
              std::abs(elapsed - ticks * tick_) <= SYNC_RATE_TOL * ticks * tick_;
  }

  State state() const { return !enabled_ ? OFF : (synced_ ? SYNC : NO_SYNC); }

  Stats stats;  // the caller's to read and clear

private:
  const double tick_;
  std::string spec_;
  bool enabled_ = false;
  long address_ = 0;
  long bus_ = 0;
  double period_ = 0.;

  bool locked_ = false;
  bool synced_ = false;
  Stats judged_;        // since the last judge
  double expect_ = 0.;  // MARGIN before the next aligned poll is to start
  double last_poll_ = 0.;
  int retries_ = 0;     // polls since the frame was due that didn't have it
  int misses_ = 0;
};
