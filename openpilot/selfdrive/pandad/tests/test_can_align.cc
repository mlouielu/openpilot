#include <algorithm>
#include <cstdlib>
#include <functional>
#include <random>
#include <utility>
#include <vector>

#include "common/tests/native_test.h"
#include "selfdrive/pandad/can_align.h"

const double TICK = 0.01;

// pandad's main loop against a panda that receives one periodic frame: how long each frame waited for its poll
struct Loop {
  double period = 0.02;       // of the frame, by pandad's clock
  std::function<double(double)> period_at;  // of the frame at a time, when set
  double jitter = 50e-6;      // of its arrival
  double work = 0.4e-3;       // the loop's other work per tick
  double poll_min = 0.7e-3;   // one read of the panda takes from poll_min to poll_max
  double poll_max = 0.7e-3;
  bool silent = false;        // the frame has stopped
  std::vector<double> stalls;  // pandad is held up stall before the first read at or after each of these
  double stall = 12e-3;
  int in_sync = 0;            // of the seconds judged
  int judged = 0;
  int polls = 0;
  int ticks = 0;
  std::vector<std::pair<bool, double>> seconds;  // per second judged: in sync, the longest wait

  // the frame is with openpilot within this of arriving: the read that had it, and one retry before it
  double limit() const { return 2 * poll_max + CanAlign::RETRY_GAP + 0.5e-3; }

  // from start to start + seconds, the frame's first arrival first_arrival after start. (arrival, wait) per frame
  std::vector<std::pair<double, double>> run(CanAlign &align, double duration, double first_arrival,
                                             bool aligned = true, double start = 0.) {
    std::mt19937 gen(1);
    std::uniform_real_distribution<double> noise(-jitter, jitter);
    std::uniform_real_distribution<double> poll(poll_min, poll_max);
    std::vector<std::pair<double, double>> waits;
    double now = start, next_tick = start + TICK, base = start + first_arrival, arrival = base, worst = 0.;
    double end = start + duration;
    size_t next_stall = 0;
    auto read = [&]() {
      if (next_stall < stalls.size() && now >= stalls[next_stall]) {
        now += stall;
        next_stall++;
      }
      double began = now, took = poll(gen);
      now += took;
      polls++;
      bool seen = false;
      while (arrival <= began + took / 2) {  // what the panda had halfway through the read
        if (!silent) {
          seen = true;
          waits.emplace_back(arrival, now - arrival);
          worst = std::max(worst, now - arrival);
        }
        base += period_at ? period_at(base) : period;
        arrival = base + noise(gen);
      }
      if (aligned) align.polled(began, seen);
    };
    double judged_at = now;
    while (now < end) {
      if (aligned && ticks > 0 && ticks % 100 == 0) {
        align.judge(now - judged_at);
        judged_at = now;
        judged++;
        in_sync += align.state() == CanAlign::SYNC;
        seconds.emplace_back(align.state() == CanAlign::SYNC, worst);
        worst = 0.;
      }
      ticks++;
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

// the waits of the frames arriving after t
std::vector<double> after(const std::vector<std::pair<double, double>> &waits, double t) {
  std::vector<double> out;
  for (const auto &w : waits) {
    if (w.first > t) out.push_back(w.second);
  }
  return out;
}

// the waits from the n-th frame on
std::vector<double> tail(const std::vector<std::pair<double, double>> &waits, size_t n) {
  std::vector<double> out;
  for (size_t i = n; i < waits.size(); i++) out.push_back(waits[i].second);
  return out;
}

void test_spec() {
  CanAlign align(TICK);
  CHECK(align.configure("") && !align.enabled());
  CHECK(align.configure("539 0 20") && align.enabled());
  CHECK(align.matches(539, 0) && !align.matches(539, 128) && !align.matches(540, 0));
  CHECK(align.period() == 0.02);
  align.read_took(0.7e-3);
  align.read_took(1.1e-3);
  CHECK(align.stats.reads == 2);
  CHECK(std::abs(align.stats.read_sum - 1.8e-3) < 1e-12);
  CHECK(align.stats.read_max == 1.1e-3);
  CHECK(!align.configure("539 0 25") && !align.enabled());  // not a whole number of ticks
  CHECK(!align.configure("539 0 5") && !align.enabled());   // faster than the ticks
  CHECK(!align.configure("539") && !align.enabled());
  CHECK(align.configure("") && !align.enabled());
  CHECK(align.shift(1.) == 0. && !align.waiting(1.));
  CHECK(align.state() == CanAlign::OFF);
  align.judge(1.);
  CHECK(align.state() == CanAlign::OFF);
}

void test_unaligned_waits_up_to_a_tick() {
  // a frame period a little off pandad's clock walks through every phase: the wait is anything up to a tick
  CanAlign align(TICK);
  Loop loop;
  loop.period = 0.02001;
  auto waits = tail(loop.run(align, 60., 0.0031, false), 0);
  CHECK(percentile(waits, 0.5) > 3e-3);
  CHECK(percentile(waits, 0.99) > 9e-3);
}

void test_locks_on_from_any_phase() {
  // a read of the panda as short as none, as on the comma four (0.6 to 0.9 ms), and longer
  for (double poll : {0.15e-3, 0.7e-3, 1.2e-3}) {
    for (double first : {0.0001, 0.0031, 0.0062, 0.0099, 0.0131, 0.0199}) {
      CanAlign align(TICK);
      CHECK(align.configure("539 0 20"));
      Loop loop;
      loop.poll_min = loop.poll_max = poll;
      auto locked = tail(loop.run(align, 10., first), 100);  // after the first 2 s
      CHECK(align.locked());
      CHECK(percentile(locked, 1.) < loop.limit());
      CHECK(align.stats.missed == 0);
      CHECK(loop.ticks >= 998);  // and the ticks kept their rate
      CHECK(loop.ticks <= 1002);
      CHECK(loop.in_sync >= loop.judged - 2);  // in sync but for the first seconds
    }
  }
}

void test_follows_a_drifting_clock() {
  // 500 ppm between the radar's clock and pandad's, far more than two crystals differ by
  for (double period : {0.02001, 0.01999}) {
    CanAlign align(TICK);
    CHECK(align.configure("539 0 20"));
    Loop loop;
    loop.period = period;
    auto locked = tail(loop.run(align, 60., 0.0031), 100);
    CHECK(percentile(locked, 1.) < loop.limit());
    CHECK(align.stats.missed == 0);
  }
}

void test_learns_a_slow_clock() {
  // pandad's clock 2% slow: the frame comes every 20.4 ms on it, and the fitted period says so
  for (double period : {0.0204, 0.0203}) {
    CanAlign align(TICK);
    CHECK(align.configure("539 0 20"));
    Loop loop;
    loop.period = period;
    auto waits = loop.run(align, 20., 0.0031);
    CHECK(std::abs(align.period() - period) < period * 5e-4);
    CHECK(percentile(after(waits, 3.), 1.) < loop.limit());
    CHECK(align.stats.missed == 0);
    CHECK(loop.in_sync >= loop.judged - 3);
  }
}

void test_follows_a_fast_clock() {
  // pandad's clock 2% fast: frames come 0.4 ms earlier than a 20 ms prediction, more than the early step. The gear
  // gets the poll ahead of them and the fit learns 19.6 ms
  for (double period : {0.0196, 0.0197}) {
    CanAlign align(TICK);
    CHECK(align.configure("539 0 20"));
    Loop loop;
    loop.period = period;
    auto waits = loop.run(align, 20., 0.0031);
    CHECK(std::abs(align.period() - period) < period * 5e-4);
    CHECK(percentile(after(waits, 3.), 1.) < loop.limit());
    CHECK(align.stats.missed == 0);
    CHECK(loop.in_sync >= loop.judged - 3);
  }
}

void test_follows_route_74s_clock() {
  // the frames counted per 20 s of pandad's clock in route 74's first 260 s: its clock ran from 1.5% fast to 1% slow
  const std::vector<int> counts = {997, 1000, 1000, 1015, 995, 994, 999, 1000, 990, 1005, 1004, 1000, 1001};
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.period_at = [&](double t) {
    return 20. / counts[std::min(static_cast<size_t>(t / 20.), counts.size() - 1)];
  };
  loop.poll_min = 0.6e-3;
  loop.poll_max = 0.9e-3;
  auto waits = loop.run(align, 260., 0.0031);
  CHECK(percentile(after(waits, 3.), 1.) < loop.limit());
  CHECK(align.stats.missed == 0);
  CHECK(loop.in_sync >= loop.judged - 3);
}

void test_beyond_the_period_limit_is_no_sync() {
  // 4% fast, beyond RATE_MAX: the fit is pinned, and that's no sync once there are catches to fit
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.period = 0.0192;
  loop.run(align, 20., 0.0031);
  for (size_t i = 2; i < loop.seconds.size(); i++) CHECK(!loop.seconds[i].first);
}

void test_a_stall_doesnt_move_the_poll() {
  // pandad held up 12 ms just before a frame arrives (3.0031 s, 5.0031 s, 7.0031 s): that frame waits it out, and the
  // ones after are on time, the poll neither planned late from it nor the fit bent
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.stalls = {3.0021, 5.0021, 7.0021};
  auto waits = loop.run(align, 10., 0.0031);
  std::vector<double> next;
  for (const auto &w : waits) {
    for (double s : loop.stalls) {
      if (w.first - s > 0.03 && w.first - s < 0.5) next.push_back(w.second);
    }
  }
  CHECK(!next.empty());
  CHECK(percentile(next, 1.) < loop.limit());
  CHECK(align.stats.rejected >= 1);
}

void test_stalls_dont_cost_sync() {
  // an 18 ms stall every second costs pandad a whole tick each time, while the polls stay held: still in sync
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.stall = 18e-3;
  for (int k = 1; k < 20; k++) loop.stalls.push_back(k + 0.5021);
  loop.run(align, 20., 0.0031);
  CHECK(loop.in_sync >= loop.judged - 1);
}

void test_a_clock_step_with_slow_reads() {
  // pandad's clock jumps 2% fast with reads of 1 to 1.4 ms: the gear's 2 ms steps put the poll that far early, and the
  // retries must still wait the frame out
  CanAlign align(TICK);
  CHECK(align.configure("539 0 20"));
  Loop loop;
  loop.period_at = [](double t) { return t < 5. ? 0.02 : 0.0196; };
  loop.poll_min = 1.0e-3;
  loop.poll_max = 1.4e-3;
  auto waits = loop.run(align, 15., 0.0031);
  CHECK(align.stats.missed == 0);
  CHECK(percentile(after(waits, 3.), 1.) < loop.limit());
}

void test_every_tick_and_slower_frames() {
  for (const char *spec : {"539 0 10", "539 0 20", "539 0 100"}) {
    CanAlign align(TICK);
    CHECK(align.configure(spec));
    Loop loop;
    loop.period = atof(spec + 6) * 1e-3;
    auto waits = loop.run(align, 30., 0.0031);
    CHECK(percentile(tail(waits, waits.size() / 3), 1.) < loop.limit());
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
  CHECK(loop.ticks >= 998);
  CHECK(loop.ticks <= 1002);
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
  CHECK(align.state() == CanAlign::NO_SYNC);
  CHECK(align.stats.missed == CanAlign::MAX_MISSES);
  CHECK(align.period() == 0.02);  // the fitted period goes with the lock
  CHECK(quiet.polls > 495);
  CHECK(quiet.polls < 500 + CanAlign::MAX_MISSES * 12 + 20);  // retries for the first ten periods only

  // and it locks on again when the frame is back
  Loop back;
  auto waits = back.run(align, 10., 0.0077, true, 10.);
  CHECK(align.locked());
  CHECK(percentile(tail(waits, 100), 1.) < back.limit());
}

void test_can_align() {
  test_spec();
  test_unaligned_waits_up_to_a_tick();
  test_locks_on_from_any_phase();
  test_follows_a_drifting_clock();
  test_learns_a_slow_clock();
  test_follows_a_fast_clock();
  test_follows_route_74s_clock();
  test_beyond_the_period_limit_is_no_sync();
  test_a_stall_doesnt_move_the_poll();
  test_stalls_dont_cost_sync();
  test_a_clock_step_with_slow_reads();
  test_every_tick_and_slower_frames();
  test_ticks_keep_their_rate();
  test_a_frame_that_stops_costs_a_few_retries_then_nothing();
}

int main() {
  return run_native_test(test_can_align);
}
