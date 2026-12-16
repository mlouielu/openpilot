#include <algorithm>
#include <cstdlib>
#include <random>
#include <vector>

#include "common/tests/native_test.h"
#include "selfdrive/pandad/can_align.h"

const double TICK = 0.01;

// pandad's main loop against a panda that receives one periodic frame: how long each frame waited for its poll
struct Loop {
  double period = 0.02;       // of the frame, by pandad's clock
  double jitter = 50e-6;      // of its arrival
  double work = 0.4e-3;       // the loop's other work per tick
  double poll = 0.15e-3;      // one read of the panda
  bool silent = false;        // the frame has stopped
  int polls = 0;

  // from start to start + seconds, the frame's first arrival first_arrival after start
  std::vector<double> run(CanAlign &align, double seconds, double first_arrival, bool aligned = true, double start = 0.) {
    std::mt19937 gen(1);
    std::uniform_real_distribution<double> noise(-jitter, jitter);
    std::vector<double> waits;
    double now = start, next_tick = start + TICK, base = start + first_arrival, arrival = base;
    seconds += start;
    auto read = [&]() {
      now += poll;
      polls++;
      bool seen = false;
      while (arrival <= now) {
        if (!silent) {
          seen = true;
          waits.push_back(now - arrival);
        }
        base += period;
        arrival = base + noise(gen);
      }
      if (aligned) align.polled(now, seen);
    };
    while (now < seconds) {
      read();
      while (aligned && align.waiting(now)) {
        now += CanAlign::RETRY_GAP;
        read();
      }
      now += work;
      double shift = aligned ? align.shift(std::max(next_tick, now)) : 0.;
      next_tick += shift;
      now = std::max(now, next_tick);
      next_tick = std::max(next_tick, now) + TICK;
    }
    return waits;
  }
};

double percentile(std::vector<double> v, double p) {
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(p * v.size()))];
}

std::vector<double> tail(const std::vector<double> &v, size_t skip) {
  return std::vector<double>(v.begin() + skip, v.end());
}

void test_spec() {
  CanAlign align(TICK);
  CHECK(align.configure("") && !align.enabled());
  CHECK(align.configure("539 0 20") && align.enabled());
  CHECK(align.matches(539, 0) && !align.matches(539, 128) && !align.matches(540, 0));
  CHECK(!align.configure("539 0 25") && !align.enabled());  // not a whole number of ticks
  CHECK(!align.configure("539 0 5") && !align.enabled());   // faster than the ticks
  CHECK(!align.configure("539") && !align.enabled());
  CHECK(align.configure("") && !align.enabled());
  CHECK(align.shift(1.) == 0. && !align.waiting(1.));
}

void test_unaligned_waits_up_to_a_tick() {
  // a frame period a little off pandad's clock walks through every phase: the wait is anything up to a tick
  CanAlign align(TICK);
  Loop loop;
  loop.period = 0.02001;
  auto waits = loop.run(align, 60., 0.0031, false);
  CHECK(percentile(waits, 0.5) > 3e-3);
  CHECK(percentile(waits, 0.99) > 9e-3);
}

void test_locks_on_from_any_phase() {
  for (double first : {0.0001, 0.0031, 0.0062, 0.0099, 0.0131, 0.0199}) {
    CanAlign align(TICK);
    CHECK(align.configure("539 0 20"));
    Loop loop;
    auto waits = loop.run(align, 10., first);
    auto locked = tail(waits, 100);  // after the first 2 s
    CHECK(align.locked());
    CHECK(percentile(locked, 0.5) < 0.6e-3);
    CHECK(percentile(locked, 1.) < 1.2e-3);
    CHECK(align.stats.missed == 0);
  }
}

void test_follows_a_drifting_clock() {
  // 500 ppm between the radar's clock and pandad's, far more than two crystals differ by
  for (double period : {0.02001, 0.01999}) {
    CanAlign align(TICK);
    CHECK(align.configure("539 0 20"));
    Loop loop;
    loop.period = period;
    auto waits = loop.run(align, 60., 0.0031);
    auto locked = tail(waits, 100);
    CHECK(percentile(locked, 0.5) < 0.6e-3);
    CHECK(percentile(locked, 1.) < 1.2e-3);
    CHECK(align.stats.missed == 0);
  }
}

void test_every_tick_and_slower_frames() {
  for (const char *spec : {"539 0 10", "539 0 20", "539 0 100"}) {
    CanAlign align(TICK);
    CHECK(align.configure(spec));
    Loop loop;
    loop.period = atof(spec + 6) * 1e-3;
    auto waits = loop.run(align, 30., 0.0031);
    CHECK(percentile(tail(waits, waits.size() / 3), 1.) < 1.2e-3);
  }
}

void test_ticks_keep_their_rate() {
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.run(align, 10., 0.0062);
  // about one extra read per frame at most, and no more
  CHECK(loop.polls > 990);
  CHECK(loop.polls < 1000 + 500 * 3);
}

void test_a_frame_that_stops_costs_a_few_retries_then_nothing() {
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.run(align, 5., 0.0031);
  CHECK(align.locked());
  CHECK(align.stats.missed == 0);

  Loop quiet;
  quiet.silent = true;
  quiet.run(align, 5., 0.0031, true, 5.);
  CHECK(!align.locked());
  CHECK(align.stats.missed == CanAlign::MAX_MISSES);
  CHECK(quiet.polls > 500);
  CHECK(quiet.polls < 500 + CanAlign::MAX_MISSES * 12 + 20);  // retries for the first ten periods only

  // and it locks on again when the frame is back
  Loop back;
  auto waits = back.run(align, 10., 0.0077, true, 10.);
  CHECK(align.locked());
  CHECK(percentile(tail(waits, 100), 1.) < 1.2e-3);
}

void test_can_align() {
  test_spec();
  test_unaligned_waits_up_to_a_tick();
  test_locks_on_from_any_phase();
  test_follows_a_drifting_clock();
  test_every_tick_and_slower_frames();
  test_ticks_keep_their_rate();
  test_a_frame_that_stops_costs_a_few_retries_then_nothing();
}

int main() {
  return run_native_test(test_can_align);
}
