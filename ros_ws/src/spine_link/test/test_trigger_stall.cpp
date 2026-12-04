#include <gtest/gtest.h>

#include <limits>

#include "spine_link/trigger_stall.hpp"

using spine::TriggerStallDetector;

namespace
{
constexpr double kDt = 0.005;     // Stream 4 period
constexpr double kTrig = 1.0 / 60;  // trigger period
}  // namespace

TEST(TriggerStall, HealthyTrainNeverStalls)
{
  TriggerStallDetector d;
  double newest = 100.0;
  for (int k = 0; k < 2000; ++k) {
    const double t = 100.0 + k * kDt;
    while (newest + kTrig <= t) {
      newest += kTrig;
    }
    const auto r = d.on_raw(t, true, newest);
    EXPECT_FALSE(r.stall_started) << "tick " << k;
  }
  EXPECT_FALSE(d.stalled());
}

TEST(TriggerStall, TriggersStopThenResume)
{
  TriggerStallDetector d;
  int started = 0, ended = 0;
  bool never_seen_flag = true;
  const double stop_at = 102.0;
  for (int k = 0; k < 1600; ++k) {
    const double t = 100.0 + k * kDt;
    // Triggers run until 102.0, pause 2 s, then resume at 104.0.
    const double newest = t < stop_at ? t : (t < 104.0 ? stop_at : t);
    const auto r = d.on_raw(t, true, newest);
    if (r.stall_started) {
      ++started;
      never_seen_flag = r.never_seen;
      EXPECT_GT(t - stop_at, 0.5);
      EXPECT_LT(t - stop_at, 0.5 + 2 * kDt);
    }
    ended += r.stall_ended ? 1 : 0;
  }
  EXPECT_EQ(started, 1) << "one episode, counted once";
  EXPECT_EQ(ended, 1);
  EXPECT_FALSE(never_seen_flag);
}

TEST(TriggerStall, FiresWhenStream4FlowsAndNoTriggerWasEverSeen)
{
  TriggerStallDetector d;
  int started = 0;
  for (int k = 0; k < 400; ++k) {
    const double t = 50.0 + k * kDt;
    const auto r = d.on_raw(t, false, 0.0);
    if (r.stall_started) {
      ++started;
      EXPECT_TRUE(r.never_seen);
      EXPECT_GT(t - 50.0, 0.5);
      EXPECT_LT(t - 50.0, 0.5 + 2 * kDt);
    }
  }
  EXPECT_EQ(started, 1);
  EXPECT_TRUE(d.stalled());
  // The first trigger ends it.
  const auto r = d.on_raw(52.0, true, 52.0);
  EXPECT_TRUE(r.stall_ended);
}

// A robot-program restart: Stream 4 resumes (clock kept running) before Stream 3 does. The grace
// period after reset() means a few packets of Stream 4 against the old run's trigger don't count.
TEST(TriggerStall, RestartGraceDoesNotCountTheResumeRace)
{
  TriggerStallDetector d;
  for (int k = 0; k < 200; ++k) {
    d.on_raw(100.0 + k * kDt, true, 100.0 + k * kDt);
  }
  d.reset();  // Stream 4 detected the restart; new run starts 3 s later in RIO time
  const double old_newest = 100.0 + 199 * kDt;
  for (int k = 0; k < 10; ++k) {  // 50 ms of Stream 4 before Stream 3 resumes
    const auto r = d.on_raw(104.0 + k * kDt, true, old_newest);
    EXPECT_FALSE(r.stall_started);
  }
  for (int k = 10; k < 400; ++k) {
    const double t = 104.0 + k * kDt;
    const auto r = d.on_raw(t, true, t);
    EXPECT_FALSE(r.stall_started);
  }
}

TEST(TriggerStall, NaNSampleIsIgnored)
{
  TriggerStallDetector d;
  const auto r = d.on_raw(std::numeric_limits<double>::quiet_NaN(), false, 0.0);
  EXPECT_FALSE(r.stall_started);
  for (int k = 0; k < 50; ++k) {
    EXPECT_FALSE(d.on_raw(10.0 + k * kDt, false, 0.0).stall_started);  // 0.25 s: still in grace
  }
}
