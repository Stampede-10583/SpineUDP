// Session handshake core (docs/session-handshake.md sections 3-7): scripted event sequences with
// an injected monotonic now_ns. A Harness drives the core with a fake RIO (NT row, pulser with the
// k-pulse start gap, answer, LIVE) and a fake TavSLAM (status row, FOUND / NOT_FOUND / NO_LOCK /
// silent), in 5 ms steps. Rows go every 100 ms, triggers at the configured period.
//
// "Failure" below means the core's fail(): failures + 1, last_reason, BACKOFF. "Fault" means the
// operator-visible session fault code (section 6). The two are kept apart in every test.
#include <gtest/gtest.h>

#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <vector>

#include "spine_link/session_core.hpp"

using namespace spine::session;

// ------------------------------------------------------------------------------------------
// Allocation counter (global operator new replaced in this test binary)
// ------------------------------------------------------------------------------------------
namespace
{
std::atomic<long> g_allocs{0};
}  // namespace

void * operator new(std::size_t n)
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void * p = std::malloc(n ? n : 1)) {
    return p;
  }
  throw std::bad_alloc();
}
void * operator new[](std::size_t n)
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void * p = std::malloc(n ? n : 1)) {
    return p;
  }
  throw std::bad_alloc();
}
// The replacements below pair malloc with free; GCC cannot see that through operator new.
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
void operator delete(void * p) noexcept {std::free(p);}
void operator delete[](void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
void operator delete[](void * p, std::size_t) noexcept {std::free(p);}
// Every other variant too, so nothing reaches a non-replaced allocator (ASan checks the pairing).
void * operator new(std::size_t n, const std::nothrow_t &) noexcept
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n ? n : 1);
}
void * operator new[](std::size_t n, const std::nothrow_t &) noexcept
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n ? n : 1);
}
void operator delete(void * p, const std::nothrow_t &) noexcept {std::free(p);}
void operator delete[](void * p, const std::nothrow_t &) noexcept {std::free(p);}
void * operator new(std::size_t n, std::align_val_t a)
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  const auto al = static_cast<std::size_t>(a);
  if (void * p = std::aligned_alloc(al, (n + al - 1) / al * al)) {
    return p;
  }
  throw std::bad_alloc();
}
void * operator new[](std::size_t n, std::align_val_t a) {return operator new(n, a);}
void operator delete(void * p, std::align_val_t) noexcept {std::free(p);}
void operator delete[](void * p, std::align_val_t) noexcept {std::free(p);}
void operator delete(void * p, std::size_t, std::align_val_t) noexcept {std::free(p);}
void operator delete[](void * p, std::size_t, std::align_val_t) noexcept {std::free(p);}

namespace
{
constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kSec = 1'000 * kMs;
constexpr std::int64_t kStep = 5 * kMs;
constexpr std::int64_t kRowPeriod = 100 * kMs;

std::int64_t bits_of(double d) {return std::bit_cast<std::int64_t>(d);}

enum class TavMode {kFound, kNotFound, kNoLock, kSilent};
enum class Corrupt {kNone, kWrongSid, kWrongN, kNoSeq, kWrongBits, kOldSeq, kOldestSeq};

struct TrigRec
{
  std::int64_t seq;
  double ts;
};

struct Harness
{
  Config cfg;
  SessionCore core;
  std::int64_t now = 1'000 * kSec;
  double period_s;
  std::int64_t period_ns;
  std::int64_t next_trig_ns;
  std::int64_t next_row_ns;

  // Fake RIO.
  bool rio_on = true;
  bool rio_bump = true;
  bool rio_echo = true;
  bool auto_answer = true;
  bool auto_live = true;
  bool deliver_triggers = true;
  int rio_skip_k = 2;
  double s_gap_override = 0.0;
  Corrupt corrupt = Corrupt::kNone;
  std::int64_t echo_sid_override = 0;
  std::int64_t rio_sid = 0x1111;
  std::int64_t rio_hb = 0;
  std::int64_t rio_state = 0;
  std::int64_t ans_n = 0;
  std::int64_t start_seq = -1;
  std::int64_t start_bits = 0;
  std::int64_t echo_sid = 0;
  std::int64_t echo_hb = 0;
  std::int64_t last_answered = 0;
  std::int64_t pending_n = 0;
  int skip_left = 0;
  bool fire_s = false;
  std::int64_t tick = 0;
  double rio_t0 = 50.0;
  std::int64_t trig_seq = -1;
  double last_ts = 0.0;
  std::vector<TrigRec> log;

  // Fake TavSLAM.
  bool tav_on = true;
  bool tav_bump = true;
  std::uint8_t tav_ready = 1;
  TavMode tav_mode = TavMode::kFound;
  std::uint64_t tav_instance = 0x7777;
  std::uint64_t tav_counter = 0;
  std::int64_t tav_request_n = 0;
  std::int64_t tav_answered_n = 0;
  TavslamStatusRow tav_row{};

  explicit Harness(const Config & c = Config{}, std::uint64_t seed = 42)
  : cfg(c), core(c, seed, 9), period_s(c.trigger_period_s),
    period_ns(std::llround(c.trigger_period_s * 1e9)),
    next_trig_ns(now + period_ns), next_row_ns(now + kRowPeriod)
  {
    log.reserve(100000);
    tav_row.matched_start_seq = -1;
  }

  State st() const {return core.state();}
  std::int64_t orin(std::size_t i) const {return core.orin_row()[i];}

  double ts_of(std::int64_t seq) const
  {
    for (auto it = log.rbegin(); it != log.rend(); ++it) {  // newest run first
      if (it->seq == seq) {return it->ts;}
    }
    return std::nan("");
  }

  void send_rio(bool bump)
  {
    if (!rio_on) {return;}
    if (bump && rio_bump) {++rio_hb;}
    if (rio_echo) {
      echo_sid = orin(orin_idx::kOrinSid);
      echo_hb = orin(orin_idx::kHb);
    }
    RioRow r;
    r.rio_sid = rio_sid;
    r.hb = rio_hb;
    r.rio_state = rio_state;
    r.echo_orin_sid = echo_sid_override != 0 ? echo_sid_override :
      (corrupt == Corrupt::kWrongSid ? echo_sid ^ 5 : echo_sid);
    r.echo_orin_hb = echo_hb;
    r.ans_n = ans_n;
    r.start_seq = start_seq;
    r.start_bits = start_bits;
    r.gap_k = 2;
    r.enabled = 1;
    core.on_rio_row(r, now);
  }

  void send_tav(bool bump)
  {
    if (!tav_on) {return;}
    if (bump && tav_bump) {++tav_counter;}
    tav_row.tavslam_instance = tav_instance;
    tav_row.counter = tav_counter;
    tav_row.ready = tav_ready;
    tav_row.ready_cam_mask = 3;
    tav_row.locked_cam_mask = 1;
    tav_row.request_n = tav_request_n;
    core.on_tavslam_status(tav_row, now);
  }

  void answer_now()
  {
    ans_n = pending_n;
    start_seq = trig_seq;
    start_bits = bits_of(last_ts);
    rio_state = static_cast<std::int64_t>(RioState::kAnswered);
    switch (corrupt) {
      case Corrupt::kWrongN: ans_n += 100; break;
      case Corrupt::kNoSeq: start_seq = -1; break;
      case Corrupt::kWrongBits: start_bits ^= 1; break;
      case Corrupt::kOldSeq:
        start_seq = trig_seq - 300;
        start_bits = bits_of(ts_of(start_seq));
        break;
      case Corrupt::kOldestSeq:
        start_seq = trig_seq - static_cast<std::int64_t>(kHistorySize) + 1;
        start_bits = bits_of(ts_of(start_seq));
        break;
      default: break;
    }
    send_rio(false);  // at once, same hb (the RIO publishes a change between its hb ticks)
  }

  void pulse()
  {
    ++tick;
    if (skip_left > 0) {
      if (--skip_left == 0) {fire_s = true;}
      return;
    }
    ++trig_seq;
    double ts = rio_t0 + static_cast<double>(tick) * period_s;
    if (fire_s && s_gap_override > 0.0) {ts = last_ts + s_gap_override;}
    last_ts = ts;
    log.push_back({trig_seq, ts});
    if (deliver_triggers) {core.on_trigger(trig_seq, ts);}
    if (fire_s) {
      fire_s = false;
      answer_now();
    }
  }

  void react()
  {
    const auto & o = core.orin_row();
    const auto live = static_cast<std::int64_t>(State::kLive);
    if (auto_answer && o[orin_idx::kState] == static_cast<std::int64_t>(State::kRequesting) &&
      o[orin_idx::kReqN] != 0 && o[orin_idx::kReqN] != last_answered)
    {
      last_answered = o[orin_idx::kReqN];
      pending_n = last_answered;
      rio_state = static_cast<std::int64_t>(RioState::kGapPending);
      if (rio_skip_k == 0) {fire_s = true;} else {skip_left = rio_skip_k;}
    }
    if (auto_live && rio_state == static_cast<std::int64_t>(RioState::kAnswered) &&
      o[orin_idx::kState] == live && o[orin_idx::kEchoRioSid] == rio_sid &&
      o[orin_idx::kReqN] == ans_n && o[orin_idx::kLiveStartSeq] == start_seq &&
      o[orin_idx::kLiveStartBits] == start_bits)
    {
      rio_state = static_cast<std::int64_t>(RioState::kLive);
      send_rio(false);
    }
    if (rio_state == static_cast<std::int64_t>(RioState::kLive) && o[orin_idx::kState] != live) {
      rio_state = static_cast<std::int64_t>(RioState::kWaitOrin);
    }
    const auto & s = core.spine_row();
    if (tav_mode != TavMode::kSilent && s.live == 0 && s.start_seq >= 0 &&
      s.session_n != tav_answered_n)
    {
      tav_answered_n = s.session_n;
      tav_row.matched_orin_sid = s.orin_sid;
      tav_row.matched_session_n = s.session_n;
      tav_row.matched_start_seq = s.start_seq;
      tav_row.matched_start_stamp_bits = std::bit_cast<std::uint64_t>(ts_of(s.start_seq));
      tav_row.match_outcome = static_cast<std::uint8_t>(
        tav_mode == TavMode::kFound ? MatchOutcome::kFound :
        tav_mode == TavMode::kNotFound ? MatchOutcome::kNotFound : MatchOutcome::kNoLock);
    }
  }

  void step()
  {
    now += kStep;
    while (now >= next_trig_ns) {
      pulse();
      next_trig_ns += period_ns;
    }
    if (now >= next_row_ns) {
      send_rio(true);
      send_tav(true);
      next_row_ns += kRowPeriod;
    }
    core.advance(now);
    react();
  }

  void run(std::int64_t d)
  {
    const std::int64_t end = now + d;
    while (now < end) {step();}
  }

  template<class P>
  bool run_until(P pred, std::int64_t max_ns)
  {
    const std::int64_t end = now + max_ns;
    while (now < end) {
      step();
      if (pred()) {return true;}
    }
    return false;
  }

  bool until_state(State s, std::int64_t max_ns = 5 * kSec)
  {
    return run_until([&] {return core.state() == s;}, max_ns);
  }

  bool go_live(std::int64_t max_ns = 5 * kSec)
  {
    return run_until(
      [&] {
        return core.state() == State::kLive &&
        rio_state == static_cast<std::int64_t>(RioState::kLive);
      }, max_ns);
  }

  // Monotonic clock jump: the harness's own schedules re-anchor (no catch-up burst).
  void jump(std::int64_t d)
  {
    now += d;
    next_trig_ns = now + period_ns;
    next_row_ns = now + kRowPeriod;
    core.advance(now);
    react();
  }

  void restart_rio(std::int64_t sid)
  {
    rio_sid = sid;
    rio_hb = 0;
    rio_state = static_cast<std::int64_t>(RioState::kWaitOrin);
    ans_n = 0;
    start_seq = -1;
    start_bits = 0;
    last_answered = 0;
    skip_left = 0;
    fire_s = false;
    send_rio(false);  // the seeding row
  }

  void restart_tav(std::uint64_t inst)
  {
    tav_instance = inst;
    tav_counter = 0;
    tav_row = TavslamStatusRow{};
    tav_row.matched_start_seq = -1;
    tav_answered_n = 0;
    tav_request_n = 0;
    send_tav(false);  // the seeding row
  }

  void normal()
  {
    rio_on = true;
    tav_on = true;
    auto_answer = true;
    deliver_triggers = true;
    tav_mode = TavMode::kFound;
    tav_ready = 1;
  }

  // Puts the core in state s for the restart tests; the RIO and TavSLAM are known in all cases.
  ::testing::AssertionResult reach(State s)
  {
    switch (s) {
      case State::kNotReady:
        tav_ready = 0;  // TavSLAM rows rise, but it reports not ready
        run(300 * kMs);
        break;
      case State::kWaitRio:
        auto_answer = false;
        if (!until_state(State::kRequesting)) {return ::testing::AssertionFailure() << "req";}
        rio_on = false;
        run(700 * kMs);
        break;
      case State::kRequesting:
        auto_answer = false;
        if (!run_until([&] {return core.counters().starts == 1;}, 2 * kSec)) {
          return ::testing::AssertionFailure() << "no request";
        }
        break;
      case State::kMatching:
        deliver_triggers = false;
        until_state(State::kMatching);
        break;
      case State::kConfirming:
        tav_mode = TavMode::kSilent;
        until_state(State::kConfirming);
        break;
      case State::kBackoff:
        tav_mode = TavMode::kNotFound;
        until_state(State::kBackoff);
        break;
      case State::kLive:
        go_live();
        break;
    }
    if (core.state() != s) {
      return ::testing::AssertionFailure() << "state " << static_cast<int>(core.state());
    }
    return ::testing::AssertionSuccess();
  }
};

}  // namespace

// ------------------------------------------------------------------------------------------
// Normal start
// ------------------------------------------------------------------------------------------
TEST(SessionCore, NormalStartToLive)
{
  Harness h;
  std::vector<State> seen;
  seen.push_back(h.st());
  for (int i = 0; i < 1000 && !(h.st() == State::kLive && h.rio_state == 3); ++i) {
    h.step();
    if (h.st() != seen.back()) {seen.push_back(h.st());}
  }
  // MATCHING passes in the same call that takes the answer, so it may not be observed between
  // steps; every other state must be, in this order.
  std::vector<State> filtered;
  for (auto s : seen) {
    if (s != State::kMatching) {filtered.push_back(s);}
  }
  EXPECT_EQ(filtered, (std::vector<State>{State::kNotReady, State::kRequesting,
    State::kConfirming, State::kLive}));
  ASSERT_EQ(h.st(), State::kLive);
  EXPECT_EQ(h.core.request_n(), 1);
  EXPECT_NE(h.core.orin_sid(), 0u);
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.core.counters().starts, 1);
  EXPECT_EQ(h.core.counters().lives, 1);
  EXPECT_EQ(h.core.live_start_seq(), h.start_seq);
  EXPECT_EQ(h.core.spine_row().live, 1);
  EXPECT_EQ(h.core.spine_row().start_seq, h.start_seq);
  EXPECT_EQ(h.core.spine_row().start_stamp_bits, static_cast<std::uint64_t>(h.start_bits));
  EXPECT_EQ(h.orin(orin_idx::kLiveStartSeq), h.start_seq);
  EXPECT_EQ(h.orin(orin_idx::kLiveStartBits), h.start_bits);
  // S came after exactly k = 2 skipped pulses: 3 periods after S-1, consecutive triggerSeq.
  EXPECT_NEAR(h.ts_of(h.start_seq) - h.ts_of(h.start_seq - 1), 3 * h.period_s, 1e-9);
  // And it stays LIVE.
  h.run(20 * kSec);
  EXPECT_EQ(h.st(), State::kLive);
  EXPECT_EQ(h.core.counters().lives, 1);
  EXPECT_EQ(h.core.counters().failures_total, 0);
}

TEST(SessionCore, FirstRowOfEachSideOnlySeeds)
{
  Harness h;
  h.run(100 * kMs);  // the first rows of both sides arrived at exactly +100 ms
  EXPECT_EQ(h.rio_hb, 1);
  EXPECT_FALSE(h.core.rio_fresh());
  EXPECT_FALSE(h.core.tavslam_ready());
  EXPECT_EQ(h.st(), State::kNotReady);
  h.run(100 * kMs);  // second rows: both rose
  EXPECT_TRUE(h.core.rio_fresh());
  EXPECT_TRUE(h.core.tavslam_ready());
  EXPECT_EQ(h.st(), State::kRequesting);
  EXPECT_EQ(h.core.request_n(), 1);
}

// ------------------------------------------------------------------------------------------
// RIO restart (new rio_sid) in each state
// ------------------------------------------------------------------------------------------
TEST(SessionCoreRioRestart, InNotReady)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kNotReady));
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.st(), State::kNotReady);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.core.request_n(), 1);
}

TEST(SessionCoreRioRestart, InWaitRio)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kWaitRio));
  h.rio_on = true;
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.st(), State::kWaitRio);  // the new run's first row only seeds
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreRioRestart, InRequesting)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  const auto sid1 = h.core.orin_sid();
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.st(), State::kWaitRio);
  EXPECT_EQ(h.orin(orin_idx::kReqN), 0);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
  EXPECT_NE(h.core.orin_sid(), sid1);
}

TEST(SessionCoreRioRestart, InMatching)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.st(), State::kWaitRio);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreRioRestart, InConfirming)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.st(), State::kWaitRio);
  EXPECT_EQ(h.core.spine_row().start_seq, -1);  // the pending start is withdrawn from TavSLAM
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreRioRestart, InBackoffKeepsTheDeadline)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kBackoff));
  const auto deadline = h.core.backoff_until_ns();
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.core.failures(), 1);
  h.normal();
  // The new RIO is fresh after its second row, but the back-off still stands (A2).
  ASSERT_TRUE(h.run_until([&] {return h.core.rio_fresh();}, 1 * kSec));
  EXPECT_LT(h.now, deadline);
  EXPECT_EQ(h.st(), State::kBackoff);
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 2;}, 3 * kSec));
  EXPECT_GE(h.now, deadline);
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 1);
}

TEST(SessionCoreRioRestart, InLiveShortIsAFailure)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kLive));
  const std::int64_t t = h.now;
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.core.failures(), 1);
  EXPECT_EQ(h.core.last_reason(), Reason::kRioRestart);
  EXPECT_EQ(h.core.backoff_until_ns(), t + 1 * kSec);
  EXPECT_EQ(h.st(), State::kWaitRio);
  ASSERT_TRUE(h.until_state(State::kBackoff, 1 * kSec));
  ASSERT_TRUE(h.until_state(State::kRequesting, 2 * kSec));
  EXPECT_EQ(h.now, t + 1 * kSec);
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreRioRestart, InLiveLongIsNotAFailure)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kLive));
  h.run(10 * kSec + 100 * kMs);
  ASSERT_EQ(h.st(), State::kLive);
  h.restart_rio(0x2222);
  EXPECT_EQ(h.core.counters().rio_restarts, 1);
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.last_reason(), Reason::kRioRestart);
  EXPECT_EQ(h.st(), State::kWaitRio);
  ASSERT_TRUE(h.run_until([&] {return h.st() != State::kWaitRio;}, 1 * kSec));
  EXPECT_EQ(h.st(), State::kRequesting);  // no back-off
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.request_n(), 2);
}

// ------------------------------------------------------------------------------------------
// TavSLAM restart (new tavslam_instance) in each state
// ------------------------------------------------------------------------------------------
TEST(SessionCoreTavRestart, InNotReady)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kNotReady));
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.st(), State::kNotReady);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.orin(orin_idx::kTavslamInstance), 0x8888);
}

TEST(SessionCoreTavRestart, InWaitRio)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kWaitRio));
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.st(), State::kNotReady);  // the new instance only seeds
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreTavRestart, InRequesting)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.st(), State::kNotReady);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreTavRestart, InMatching)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.st(), State::kNotReady);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreTavRestart, InConfirming)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.st(), State::kNotReady);
  EXPECT_EQ(h.core.spine_row().for_tavslam_instance, 0x8888u);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreTavRestart, InBackoffKeepsTheDeadline)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kBackoff));
  const auto deadline = h.core.backoff_until_ns();
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  h.normal();
  ASSERT_TRUE(h.run_until([&] {return h.core.tavslam_ready();}, 1 * kSec));
  EXPECT_LT(h.now, deadline);
  EXPECT_EQ(h.st(), State::kBackoff);
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 2;}, 3 * kSec));
  EXPECT_GE(h.now, deadline);
  ASSERT_TRUE(h.go_live());
}

TEST(SessionCoreTavRestart, InLiveShortIsAFailure)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kLive));
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.core.failures(), 1);
  EXPECT_EQ(h.core.last_reason(), Reason::kTavslamRestart);
  EXPECT_EQ(h.st(), State::kNotReady);
  ASSERT_TRUE(h.until_state(State::kBackoff, 1 * kSec));
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.request_n(), 2);
}

TEST(SessionCoreTavRestart, InLiveLongIsNotAFailure)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kLive));
  h.run(10 * kSec + 100 * kMs);
  h.restart_tav(0x8888);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 1);
  EXPECT_EQ(h.core.failures(), 0);
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.last_reason(), Reason::kTavslamRestart);
  ASSERT_TRUE(h.run_until([&] {return h.st() != State::kNotReady;}, 1 * kSec));
  EXPECT_EQ(h.st(), State::kRequesting);
  ASSERT_TRUE(h.go_live());
}

// ------------------------------------------------------------------------------------------
// Freshness
// ------------------------------------------------------------------------------------------
TEST(SessionCore, DuplicatedRioRowDoesNotRefresh)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.rio_bump = false;  // rows keep coming every 100 ms, with the same hb
  const std::int64_t last_rise = h.next_row_ns - kRowPeriod;
  ASSERT_TRUE(h.until_state(State::kWaitRio, 1 * kSec));
  EXPECT_EQ(h.now, last_rise + 500 * kMs + kStep);
  EXPECT_EQ(h.core.last_reason(), Reason::kRioStale);
  EXPECT_EQ(h.core.failures(), 1);
}

TEST(SessionCore, DuplicatedStatusRowDoesNotRefresh)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.tav_bump = false;
  const std::int64_t last_rise = h.next_row_ns - kRowPeriod;
  ASSERT_TRUE(h.until_state(State::kNotReady, 1 * kSec));
  EXPECT_EQ(h.now, last_rise + 500 * kMs + kStep);
  EXPECT_EQ(h.core.last_reason(), Reason::kTavslamStale);
  EXPECT_EQ(h.core.failures(), 1);
}

TEST(SessionCore, SameHbRioRowContentIsTaken)
{
  Harness h;
  h.deliver_triggers = true;
  ASSERT_TRUE(h.run_until([&] {return h.rio_state == 2;}, 2 * kSec));
  // The answer row carried the same hb as the row before it; the core acted on it at once.
  EXPECT_TRUE(h.st() == State::kConfirming || h.st() == State::kLive);
}

TEST(SessionCore, LowerHbRioRowIsIgnored)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  RioRow r;
  r.rio_sid = h.rio_sid;
  r.hb = h.rio_hb - 1;
  r.echo_orin_sid = h.echo_sid;
  r.ans_n = h.ans_n;
  r.start_seq = h.start_seq;
  r.start_bits = h.start_bits ^ 1;  // would be ANSWER_CHANGED if taken
  const auto ignored = h.core.counters().rows_ignored;
  h.core.on_rio_row(r, h.now);
  EXPECT_EQ(h.core.counters().rows_ignored, ignored + 1);
  EXPECT_EQ(h.st(), State::kConfirming);
}

TEST(SessionCore, ZeroIdsAreIgnored)
{
  Harness h;
  RioRow r;
  r.rio_sid = 0;
  r.hb = 5;
  h.core.on_rio_row(r, h.now);
  TavslamStatusRow t;
  t.tavslam_instance = 0;
  t.counter = 5;
  t.ready = 1;
  h.core.on_tavslam_status(t, h.now);
  EXPECT_EQ(h.core.counters().rows_ignored, 2);
  EXPECT_EQ(h.orin(orin_idx::kEchoRioSid), 0);
  EXPECT_EQ(h.orin(orin_idx::kTavslamInstance), 0);
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().rio_restarts, 0);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 0);
}

TEST(SessionCore, QuietRioReturnsWithNewRequest)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  const auto sid1 = h.core.orin_sid();
  h.rio_on = false;
  ASSERT_TRUE(h.until_state(State::kWaitRio, 1 * kSec));
  EXPECT_EQ(h.orin(orin_idx::kReqN), 0);
  h.run(1 * kSec);
  EXPECT_EQ(h.st(), State::kWaitRio);
  h.normal();
  ASSERT_TRUE(h.until_state(State::kRequesting, 1 * kSec));
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.request_n(), 2);
  EXPECT_NE(h.core.orin_sid(), sid1);
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.counters().rio_restarts, 0);
}

TEST(SessionCore, RioAbsentEventIsImmediate)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  h.core.on_rio_absent(h.now);
  EXPECT_EQ(h.st(), State::kWaitRio);
  EXPECT_FALSE(h.core.rio_fresh());
}

TEST(SessionCore, QuietTavslamReturnsWithNewRequest)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  h.tav_on = false;
  ASSERT_TRUE(h.until_state(State::kNotReady, 1 * kSec));
  h.run(1 * kSec);
  EXPECT_EQ(h.st(), State::kNotReady);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.request_n(), 2);
  EXPECT_EQ(h.core.counters().failures_total, 0);
  EXPECT_EQ(h.core.counters().tavslam_restarts, 0);
}

TEST(SessionCore, TavslamNotReadyFlagMeansNotReady)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.tav_ready = 0;  // rows still rise
  h.run(150 * kMs);
  EXPECT_EQ(h.st(), State::kNotReady);
  EXPECT_EQ(h.core.last_reason(), Reason::kTavslamStale);
}

// ------------------------------------------------------------------------------------------
// Clock
// ------------------------------------------------------------------------------------------
TEST(SessionCore, MonotonicClockGoingBackwardsPassesNoTime)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  const auto hb = h.core.hb();
  // Rows from both sides and an advance arrive stamped an hour in the past.
  const std::int64_t real = h.now;
  h.now = real - 3600 * kSec;
  h.send_rio(true);
  h.send_tav(true);
  h.core.advance(h.now);
  h.now = real;
  EXPECT_EQ(h.core.counters().clock_backwards, 3);
  EXPECT_EQ(h.core.hb(), hb);
  EXPECT_EQ(h.st(), State::kLive);
  h.step();
  EXPECT_EQ(h.st(), State::kLive);  // the rises were taken at the clamped time, not an hour ago
  h.run(2 * kSec);
  EXPECT_EQ(h.st(), State::kLive);
  EXPECT_EQ(h.core.counters().failures_total, 0);
}

TEST(SessionCore, MonotonicClockJumpingForwardOneHour)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  const auto hb = h.core.hb();
  h.jump(3600 * kSec);
  EXPECT_EQ(h.core.hb(), hb + 1);  // +1, not 36000
  EXPECT_EQ(h.st(), State::kNotReady);  // both sides' timers expired
  EXPECT_EQ(h.core.failures(), 1);      // T_stable was never observed (A4)
  h.core.advance(h.now + kStep);
  EXPECT_EQ(h.core.hb(), hb + 1);  // grid re-anchored: no burst
  h.core.advance(h.now + 100 * kMs);
  EXPECT_EQ(h.core.hb(), hb + 2);
  h.now += 100 * kMs;
  ASSERT_TRUE(h.go_live(5 * kSec));
}

TEST(SessionCore, HeartbeatGridAndChangeFlag)
{
  Config c;
  SessionCore core(c, 1, 9);
  EXPECT_TRUE(core.take_changed());  // the initial rows
  EXPECT_FALSE(core.take_changed());
  core.advance(0);
  EXPECT_EQ(core.hb(), 1);
  EXPECT_EQ(core.orin_row()[orin_idx::kHb], 1);
  const auto counter = core.spine_row().counter;
  EXPECT_TRUE(core.take_changed());
  core.advance(50 * kMs);
  EXPECT_FALSE(core.take_changed());
  core.advance(100 * kMs - 1);
  EXPECT_EQ(core.hb(), 1);
  core.advance(100 * kMs);
  EXPECT_EQ(core.hb(), 2);
  EXPECT_TRUE(core.take_changed());
  EXPECT_EQ(core.spine_row().counter, counter + 1);
  for (std::int64_t t = 105 * kMs; t <= 1000 * kMs; t += kStep) {
    core.advance(t);
  }
  EXPECT_EQ(core.hb(), 11);
  core.take_changed();
  core.set_ring_fault(Fault::kRingFull);
  EXPECT_TRUE(core.take_changed());
}

// ------------------------------------------------------------------------------------------
// Back-off, spacing, cap
// ------------------------------------------------------------------------------------------
TEST(SessionCore, BackoffDoublesToMaxStaysThereAndResetsAfterStableLive)
{
  Config c;
  c.cap_per_minute = 16;  // keep the cap out of this test
  c.fault_failures = 100;
  Harness h(c);
  h.tav_mode = TavMode::kNotFound;
  const std::int64_t want_s[] = {1, 2, 4, 8, 10, 10, 10};
  for (std::int64_t w : want_s) {
    const auto f = h.core.counters().failures_total;
    ASSERT_TRUE(h.run_until([&] {return h.core.counters().failures_total == f + 1;}, 30 * kSec));
    const std::int64_t t_fail = h.now;
    EXPECT_EQ(h.core.backoff_until_ns() - t_fail, w * kSec) << "failure " << f + 1;
    ASSERT_TRUE(h.until_state(State::kRequesting, 30 * kSec));
    EXPECT_EQ(h.now - t_fail, w * kSec);
  }
  EXPECT_EQ(h.core.failures(), 7);
  // A session LIVE for T_stable resets the count, and the next back-off starts again at T_bo0.
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.go_live(15 * kSec));
  h.run(10 * kSec + 100 * kMs);
  EXPECT_EQ(h.core.failures(), 0);
  h.tav_mode = TavMode::kNotFound;
  ++h.tav_request_n;  // TavSLAM asks for a new start: a long session ends without a failure
  ASSERT_TRUE(h.until_state(State::kRequesting, 1 * kSec));
  EXPECT_EQ(h.core.failures(), 0);
  const auto f = h.core.counters().failures_total;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().failures_total == f + 1;}, 5 * kSec));
  EXPECT_EQ(h.core.backoff_until_ns() - h.now, 1 * kSec);
}

TEST(SessionCore, BackoffHasNoOverflowForLargeFailureCounts)
{
  Config c;
  c.t_bo0_ns = 1 * kMs;
  c.t_bo_max_ns = 3600 * kSec;  // the largest valid max: doubling stops at it
  c.cap_per_minute = 16;
  c.fault_failures = 1000;
  c.t_confirm_ns = 200 * kMs;
  Harness h(c);
  h.tav_mode = TavMode::kNoLock;
  // 70 failures: 1 ms * 2^69 would overflow int64 several times over; every back-off must be
  // exactly min(1 ms * 2^(f-1), 1 h).
  std::int64_t want = 1 * kMs;
  for (int i = 0; i < 70; ++i) {
    const auto f = h.core.counters().failures_total;
    ASSERT_TRUE(h.run_until([&] {return h.core.counters().failures_total == f + 1;}, 3700 * kSec));
    ASSERT_EQ(h.core.backoff_until_ns() - h.now, want) << "failure " << f + 1;
    h.jump(h.core.backoff_until_ns() - h.now);
    want = want >= 1800 * kSec ? 3600 * kSec : want * 2;
  }
  EXPECT_EQ(want, 3600 * kSec);
}

TEST(SessionCore, MinimumSpacingBetweenRequests)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  const std::int64_t t1 = h.now;
  h.run(200 * kMs);
  h.restart_rio(0x2222);  // abandons request 1 (no failure)
  ASSERT_TRUE(h.until_state(State::kRequesting, 1 * kSec));
  EXPECT_LT(h.now, t1 + 1 * kSec);
  EXPECT_EQ(h.orin(orin_idx::kReqN), 0);  // waits in REQUESTING with no request on NT
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 2;}, 2 * kSec));
  EXPECT_EQ(h.now, t1 + 1 * kSec);
  EXPECT_EQ(h.orin(orin_idx::kReqN), 2);
}

TEST(SessionCore, PerMinuteCapBlocksAndRaisesCapFaultThenClears)
{
  Config c;
  c.t_bo0_ns = 1 * kSec;
  c.t_bo_max_ns = 1 * kSec;
  c.fault_failures = 100;
  c.t_fault_ns = 3600 * kSec;  // keep NO_SESSION out of this test
  Harness h(c);
  h.tav_mode = TavMode::kNotFound;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 1;}, 1 * kSec));
  const std::int64_t first = h.now;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 5;}, 20 * kSec));
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 6;}, 5 * kSec));
  EXPECT_EQ(h.core.session_fault(), Fault::kCapReached);  // the 6th request reached the cap
  EXPECT_EQ(h.orin(orin_idx::kFault), static_cast<std::int64_t>(Fault::kCapReached));
  // The back-off passes, but the cap holds BACKOFF until the first request leaves the window.
  h.run(first + 60 * kSec - kStep - h.now);
  EXPECT_EQ(h.core.counters().starts, 6);
  EXPECT_EQ(h.st(), State::kBackoff);
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 7;}, 1 * kSec));
  EXPECT_EQ(h.now, first + 60 * kSec);
  ASSERT_TRUE(h.go_live());
  h.run(10 * kSec - 100 * kMs);
  EXPECT_EQ(h.core.session_fault(), Fault::kCapReached);  // sticky until T_stable of LIVE
  h.run(200 * kMs);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
  EXPECT_EQ(h.orin(orin_idx::kFault), 0);
}

// ------------------------------------------------------------------------------------------
// The start gap (k = 2). "Fails" here is the failure NO_GAP (back-off), not an operator fault.
// ------------------------------------------------------------------------------------------
TEST(SessionCoreGap, KEquals2GapOfThreePeriodsPasses)
{
  Harness h;
  h.rio_skip_k = 2;
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.counters().failures_total, 0);
}

TEST(SessionCoreGap, GapOfTwoPeriodsFailsNoGap)
{
  // One pulse missing (a RIO that skipped only one tick, or one pulse a camera ignored) gives
  // 2 periods: below 2.5, so the node refuses it as NO_GAP and backs off.
  Harness h;
  h.rio_skip_k = 1;
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.core.last_reason(), Reason::kNoGap);
  EXPECT_EQ(h.core.counters().lives, 0);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);  // one failure is not a fault
}

TEST(SessionCoreGap, NoSkipFailsNoGap)
{
  Harness h;
  h.rio_skip_k = 0;
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.core.last_reason(), Reason::kNoGap);
}

TEST(SessionCoreGap, ThreeOrMoreSkippedPulsesStillMatch)
{
  for (int k : {3, 5, 9}) {
    Harness h;
    h.rio_skip_k = k;
    ASSERT_TRUE(h.go_live()) << "k " << k;
    EXPECT_EQ(h.core.counters().failures_total, 0) << "k " << k;
  }
}

TEST(SessionCoreGap, ThresholdIsExactlyKPlusHalfPeriods)
{
  // Period 0.25 s so that stamps and the 2.5-period threshold (0.625 s) are exact in binary.
  Config c;
  c.trigger_period_s = 0.25;
  {
    Harness h(c);
    h.tav_ready = 0;
    h.run(2 * kSec);  // a few triggers first, so S-1 is in the history
    h.tav_ready = 1;
    h.s_gap_override = 0.625;  // exactly (k + 0.5) periods: passes (>=)
    ASSERT_TRUE(h.go_live(5 * kSec));
    EXPECT_EQ(h.core.counters().failures_total, 0);
  }
  {
    Harness h(c);
    h.tav_ready = 0;
    h.run(2 * kSec);
    h.tav_ready = 1;
    h.s_gap_override = 0.625 - 1.0 / 1024;
    ASSERT_TRUE(h.until_state(State::kBackoff, 5 * kSec));
    EXPECT_EQ(h.core.last_reason(), Reason::kNoGap);
  }
}

// ------------------------------------------------------------------------------------------
// REQUESTING and MATCHING outcomes
// ------------------------------------------------------------------------------------------
TEST(SessionCore, NoAnswerWithinTReqFails)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kRequesting));
  const std::int64_t t_pub = h.now;
  ASSERT_TRUE(h.until_state(State::kBackoff, 3 * kSec));
  EXPECT_EQ(h.now, t_pub + 2 * kSec + kStep);  // strictly more than T_req
  EXPECT_EQ(h.core.last_reason(), Reason::kNoAnswer);
}

TEST(SessionCore, AnswerMustEchoOurSidAndNumberAndCarryS)
{
  for (Corrupt k : {Corrupt::kWrongSid, Corrupt::kWrongN, Corrupt::kNoSeq}) {
    Harness h;
    h.corrupt = k;
    ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 1;}, 1 * kSec));
    const std::int64_t t_pub = h.now;
    ASSERT_TRUE(h.until_state(State::kBackoff, 3 * kSec)) << static_cast<int>(k);
    EXPECT_EQ(h.now, t_pub + 2 * kSec + kStep) << static_cast<int>(k);
    EXPECT_EQ(h.core.last_reason(), Reason::kNoAnswer) << static_cast<int>(k);
  }
}

TEST(SessionCore, BitsMismatchFails)
{
  Harness h;
  h.corrupt = Corrupt::kWrongBits;
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.core.last_reason(), Reason::kBitsMismatch);
}

TEST(SessionCore, StartOlderThanHistoryFailsTooOld)
{
  Harness h;
  h.tav_ready = 0;
  h.run(6 * kSec);  // 360 triggers: the history (256) has wrapped
  h.corrupt = Corrupt::kOldSeq;
  h.tav_ready = 1;
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.core.last_reason(), Reason::kTooOld);
}

TEST(SessionCore, PredecessorOlderThanHistoryFailsTooOld)
{
  Harness h;
  h.tav_ready = 0;
  h.run(6 * kSec);
  h.corrupt = Corrupt::kOldestSeq;  // S is the oldest entry, so S-1 has left the history
  h.tav_ready = 1;
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.core.last_reason(), Reason::kTooOld);
}

TEST(SessionCore, StartNotYetReceivedIsWaitedFor)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  h.run(1500 * kMs);
  EXPECT_EQ(h.st(), State::kMatching);  // waiting, not a failure
  for (const auto & r : h.log) {
    h.core.on_trigger(r.seq, r.ts);  // Stream 3 catches up
  }
  EXPECT_EQ(h.st(), State::kConfirming);
  h.deliver_triggers = true;
  ASSERT_TRUE(h.go_live());
}

TEST(SessionCore, StartNeverReceivedFailsNoAnswerAtTReq)
{
  Harness h;
  h.deliver_triggers = false;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 1;}, 1 * kSec));
  const std::int64_t t_pub = h.now;
  ASSERT_TRUE(h.until_state(State::kMatching, 1 * kSec));
  ASSERT_TRUE(h.until_state(State::kBackoff, 3 * kSec));
  EXPECT_EQ(h.now, t_pub + 2 * kSec + kStep);
  EXPECT_EQ(h.core.last_reason(), Reason::kNoAnswer);
}

TEST(SessionCore, StartLostInsideTheHistoryFailsTooOld)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  for (const auto & r : h.log) {
    if (r.seq != h.start_seq) {h.core.on_trigger(r.seq, r.ts);}
  }
  h.core.on_trigger(h.start_seq + 5, h.ts_of(h.start_seq) + 1.0);
  EXPECT_EQ(h.st(), State::kBackoff);
  EXPECT_EQ(h.core.last_reason(), Reason::kTooOld);
}

TEST(SessionCore, PredecessorLostInsideTheHistoryFailsNoGap)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  for (const auto & r : h.log) {
    if (r.seq != h.start_seq - 1) {h.core.on_trigger(r.seq, r.ts);}
  }
  EXPECT_EQ(h.st(), State::kBackoff);
  EXPECT_EQ(h.core.last_reason(), Reason::kNoGap);
}

TEST(SessionCore, AnswerWithdrawnInMatchingFailsAnswerChanged)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  h.ans_n = 0;
  h.send_rio(false);
  EXPECT_EQ(h.st(), State::kBackoff);
  EXPECT_EQ(h.core.last_reason(), Reason::kAnswerChanged);
}

TEST(SessionCore, AnswerChangedInConfirmingFails)
{
  for (int which = 0; which < 4; ++which) {
    Harness h;
    ASSERT_TRUE(h.reach(State::kConfirming));
    switch (which) {
      case 0: h.ans_n += 1; break;
      case 1: h.start_seq += 1; break;
      case 2: h.start_bits ^= 1; break;
      case 3: h.echo_sid_override = h.echo_sid ^ 1; break;
    }
    h.send_rio(false);
    EXPECT_EQ(h.st(), State::kBackoff) << which;
    EXPECT_EQ(h.core.last_reason(), Reason::kAnswerChanged) << which;
  }
}

// ------------------------------------------------------------------------------------------
// CONFIRMING outcomes
// ------------------------------------------------------------------------------------------
TEST(SessionCore, NotFoundFailsAtOnce)
{
  Harness h;
  h.tav_mode = TavMode::kNotFound;
  ASSERT_TRUE(h.until_state(State::kConfirming));
  const std::int64_t t = h.now;
  ASSERT_TRUE(h.until_state(State::kBackoff, 1 * kSec));
  EXPECT_LE(h.now - t, kRowPeriod);  // on the next TavSLAM row, not at T_confirm
  EXPECT_EQ(h.core.last_reason(), Reason::kNotFound);
}

TEST(SessionCore, NoLockFailsAtOnce)
{
  Harness h;
  h.tav_mode = TavMode::kNoLock;
  ASSERT_TRUE(h.until_state(State::kConfirming));
  const std::int64_t t = h.now;
  ASSERT_TRUE(h.until_state(State::kBackoff, 1 * kSec));
  EXPECT_LE(h.now - t, kRowPeriod);
  EXPECT_EQ(h.core.last_reason(), Reason::kNoLock);
}

TEST(SessionCore, ConfirmTimeoutFails)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  const std::int64_t t = h.now;
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.now, t + 1 * kSec + kStep);
  EXPECT_EQ(h.core.last_reason(), Reason::kConfirmTimeout);
}

TEST(SessionCore, FoundForAnOldStartIsIgnored)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  const TavslamStatusRow old_found = [&] {
      TavslamStatusRow r;
      r.matched_orin_sid = h.core.orin_sid();
      r.matched_session_n = h.core.request_n();
      r.matched_start_seq = h.start_seq;
      r.matched_start_stamp_bits = static_cast<std::uint64_t>(h.start_bits);
      r.match_outcome = static_cast<std::uint8_t>(MatchOutcome::kFound);
      return r;
    }();
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));  // attempt 1: CONFIRM_TIMEOUT
  ASSERT_TRUE(h.until_state(State::kConfirming, 3 * kSec));  // attempt 2
  ASSERT_EQ(h.core.request_n(), 2);
  h.tav_row = old_found;  // TavSLAM keeps reporting FOUND for attempt 1
  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.core.last_reason(), Reason::kConfirmTimeout);
  EXPECT_EQ(h.core.counters().lives, 0);
}

TEST(SessionCore, FoundMustMatchSidNumberSeqAndBits)
{
  for (int which = -1; which < 4; ++which) {
    Harness h;
    ASSERT_TRUE(h.reach(State::kConfirming));
    TavslamStatusRow & r = h.tav_row;
    r.matched_orin_sid = h.core.orin_sid();
    r.matched_session_n = h.core.request_n();
    r.matched_start_seq = h.start_seq;
    r.matched_start_stamp_bits = static_cast<std::uint64_t>(h.start_bits);
    r.match_outcome = static_cast<std::uint8_t>(MatchOutcome::kFound);
    switch (which) {
      case 0: r.matched_orin_sid ^= 1; break;
      case 1: r.matched_session_n += 1; break;
      case 2: r.matched_start_seq += 1; break;
      case 3: r.matched_start_stamp_bits ^= 1; break;
      default: break;  // all four equal: the control case goes LIVE
    }
    h.run(1100 * kMs);
    if (which < 0) {
      EXPECT_EQ(h.core.counters().lives, 1);
    } else {
      EXPECT_EQ(h.core.counters().lives, 0) << which;
      EXPECT_EQ(h.core.last_reason(), Reason::kConfirmTimeout) << which;
    }
  }
}

TEST(SessionCore, NotFoundOrNoLockForAnotherStartIsIgnored)
{
  for (int which = 0; which < 4; ++which) {
    Harness h;
    ASSERT_TRUE(h.reach(State::kConfirming));
    TavslamStatusRow & r = h.tav_row;
    r.matched_orin_sid = h.core.orin_sid() ^ (which % 2 == 0 ? 1u : 0u);
    r.matched_session_n = h.core.request_n() + (which % 2 == 1 ? 1 : 0);
    r.match_outcome = static_cast<std::uint8_t>(which < 2 ? MatchOutcome::kNotFound :
      MatchOutcome::kNoLock);
    ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
    EXPECT_EQ(h.core.last_reason(), Reason::kConfirmTimeout) << which;
  }
}

// ------------------------------------------------------------------------------------------
// LIVE exits
// ------------------------------------------------------------------------------------------
TEST(SessionCore, RioNotLiveWithinTtoFails)
{
  Harness h;
  h.auto_live = false;
  ASSERT_TRUE(h.until_state(State::kLive));
  const std::int64_t t = h.now;
  ASSERT_TRUE(h.until_state(State::kBackoff, 1 * kSec));
  EXPECT_EQ(h.now, t + 500 * kMs + kStep);
  EXPECT_EQ(h.core.last_reason(), Reason::kRioNotLive);
}

TEST(SessionCore, RioLiveThenDroppedEndsSession)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.run(1 * kSec);  // well past T_to: RIO_NOT_LIVE does not apply once the RIO reported LIVE
  ASSERT_EQ(h.st(), State::kLive);
  h.rio_state = static_cast<std::int64_t>(RioState::kLost);
  h.auto_live = false;
  h.send_rio(false);
  EXPECT_EQ(h.st(), State::kBackoff);
  EXPECT_EQ(h.core.last_reason(), Reason::kSessionDropped);
}

TEST(SessionCore, FrozenEchoEndsLiveWithEchoTimeout)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.run(1 * kSec);
  h.rio_echo = false;  // the RIO keeps sending (hb rises) but stops echoing our hb
  const std::int64_t last_echo = h.next_row_ns - kRowPeriod;
  ASSERT_TRUE(h.run_until([&] {return h.st() != State::kLive;}, 2 * kSec));
  EXPECT_EQ(h.now, last_echo + 500 * kMs + kStep);
  EXPECT_EQ(h.core.last_reason(), Reason::kEchoTimeout);
}

TEST(SessionCore, StaleEchoOfPreviousSidDoesNotKeepLive)
{
  Harness h;
  h.tav_mode = TavMode::kNotFound;
  ASSERT_TRUE(h.until_state(State::kBackoff));
  const auto sid1 = static_cast<std::int64_t>(h.core.orin_sid());
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.go_live());
  ASSERT_NE(static_cast<std::int64_t>(h.core.orin_sid()), sid1);
  h.echo_sid_override = sid1;  // echoes keep rising, but for the previous orin_sid
  const std::int64_t t = h.now;
  ASSERT_TRUE(h.run_until([&] {return h.st() != State::kLive;}, 2 * kSec));
  EXPECT_LE(h.now - t, kRowPeriod);
  EXPECT_EQ(h.core.last_reason(), Reason::kSessionDropped);
}

TEST(SessionCore, TavslamRequestEndsLive)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  ++h.tav_request_n;
  h.run(kRowPeriod);
  EXPECT_NE(h.st(), State::kLive);
  EXPECT_EQ(h.core.last_reason(), Reason::kTavslamRequest);
  EXPECT_EQ(h.core.failures(), 1);
}

TEST(SessionCore, TavslamRequestOutsideLiveIsIgnored)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  ++h.tav_request_n;
  h.run(2 * kRowPeriod);
  EXPECT_EQ(h.st(), State::kConfirming);
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.go_live(1 * kSec));
  h.run(1 * kSec);
  EXPECT_EQ(h.st(), State::kLive);  // the old raise was not carried into LIVE
}

TEST(SessionCore, Stream3RestartInLiveEndsSession)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.core.on_stream3_restart(h.now);
  EXPECT_EQ(h.st(), State::kBackoff);
  EXPECT_EQ(h.core.last_reason(), Reason::kStream3Restart);
}

TEST(SessionCore, Stream3RestartInMatchingAbandonsWithoutFailure)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kMatching));
  h.core.on_stream3_restart(h.now);
  EXPECT_EQ(h.st(), State::kRequesting);
  EXPECT_EQ(h.orin(orin_idx::kReqN), 0);
  EXPECT_EQ(h.core.counters().failures_total, 0);
  h.normal();
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.request_n(), 2);
}

// ------------------------------------------------------------------------------------------
// Faults (operator-visible codes)
// ------------------------------------------------------------------------------------------
TEST(SessionCoreFault, FailuresRaisedAtThreeAndClearedAfterStableLive)
{
  Harness h;
  h.tav_mode = TavMode::kNotFound;
  ASSERT_TRUE(h.run_until([&] {return h.core.failures() == 2;}, 10 * kSec));
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
  ASSERT_TRUE(h.run_until([&] {return h.core.failures() == 3;}, 10 * kSec));
  EXPECT_EQ(h.core.session_fault(), Fault::kFailures);
  EXPECT_EQ(h.orin(orin_idx::kFault), 1);
  EXPECT_EQ(h.orin(orin_idx::kFailures), 3);
  EXPECT_EQ(h.orin(orin_idx::kLastReason), static_cast<std::int64_t>(Reason::kNotFound));
  EXPECT_EQ(h.core.spine_row().fault, 1u);
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.go_live(10 * kSec));
  const std::int64_t t_live = h.now;
  h.run(t_live + 10 * kSec - kStep - h.now);
  EXPECT_EQ(h.core.session_fault(), Fault::kFailures);
  EXPECT_EQ(h.core.failures(), 3);
  h.run(2 * kStep);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
  EXPECT_EQ(h.core.failures(), 0);
}

TEST(SessionCoreFault, NoSessionAfterTFaultAndClears)
{
  Config c;
  c.fault_failures = 100;
  Harness h(c);
  h.tav_mode = TavMode::kSilent;
  ASSERT_TRUE(h.until_state(State::kRequesting));
  const std::int64_t both_ready = h.now;
  h.run(both_ready + 10 * kSec - kStep - h.now);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
  h.step();
  EXPECT_EQ(h.core.session_fault(), Fault::kNoSession);
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.go_live(15 * kSec));
  h.run(10 * kSec + 50 * kMs);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
}

TEST(SessionCoreFault, NoSessionTimerRestartsWhenASideDrops)
{
  Config c;
  c.fault_failures = 100;
  Harness h(c);
  h.tav_mode = TavMode::kSilent;
  ASSERT_TRUE(h.until_state(State::kRequesting));
  h.run(6 * kSec);
  h.tav_on = false;
  h.run(1 * kSec);
  h.tav_on = true;
  h.run(9 * kSec);  // 6 + 9 s ready in total, but never 10 s in a row
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
}

TEST(SessionCoreFault, TavslamNotReadyAfterTFaultAndClears)
{
  Harness h;
  h.tav_ready = 0;
  ASSERT_TRUE(h.run_until([&] {return h.core.rio_fresh();}, 1 * kSec));
  const std::int64_t rio_fresh = h.now;
  h.run(rio_fresh + 10 * kSec - kStep - h.now);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
  h.step();
  EXPECT_EQ(h.core.session_fault(), Fault::kTavslamNotReady);
  EXPECT_EQ(h.orin(orin_idx::kFault), 4);
  h.tav_ready = 1;
  ASSERT_TRUE(h.go_live());
  h.run(10 * kSec + 50 * kMs);
  EXPECT_EQ(h.core.session_fault(), Fault::kNone);
}

TEST(SessionCoreFault, ReportsTheMostRecentlyRaisedFault)
{
  Harness h;
  h.tav_mode = TavMode::kSilent;  // CONFIRM_TIMEOUT x3 at about 1.2, 3.2, 6.2 s
  ASSERT_TRUE(h.run_until([&] {return h.core.session_fault() == Fault::kFailures;}, 10 * kSec));
  ASSERT_TRUE(h.run_until([&] {return h.core.session_fault() == Fault::kNoSession;}, 10 * kSec));
  EXPECT_EQ(h.core.counters().fault_raises, 2);
  h.run(5 * kSec);
  EXPECT_EQ(h.core.counters().fault_raises, 2);  // latched: raised once each
}

TEST(SessionCoreFault, RingFaultPassesThroughToTheRows)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.core.take_changed();
  h.core.set_ring_fault(Fault::kRingFull);
  EXPECT_TRUE(h.core.take_changed());
  EXPECT_EQ(h.core.fault(), Fault::kRingFull);
  EXPECT_EQ(h.orin(orin_idx::kFault), 10);
  EXPECT_EQ(h.core.spine_row().fault, 10u);
  h.run(1 * kSec);
  EXPECT_EQ(h.st(), State::kLive);  // a ring fault changes no state
  h.core.set_ring_fault(Fault::kNone);
  EXPECT_EQ(h.orin(orin_idx::kFault), 0);
}

TEST(SessionCoreFault, SessionFaultTakesPrecedenceOverRingFault)
{
  Harness h;
  h.core.set_ring_fault(Fault::kRingStaleConsumer);
  h.tav_mode = TavMode::kNotFound;
  ASSERT_TRUE(h.run_until([&] {return h.core.failures() == 3;}, 10 * kSec));
  EXPECT_EQ(h.core.fault(), Fault::kFailures);
  EXPECT_EQ(h.orin(orin_idx::kFault), 1);
  EXPECT_EQ(h.core.ring_fault(), Fault::kRingStaleConsumer);
}

// ------------------------------------------------------------------------------------------
// The layer 2 pose gate
// ------------------------------------------------------------------------------------------
TEST(SessionCoreGate, ExactBitsOfSOrLaterPass)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.run(100 * kMs);
  const double s = h.ts_of(h.start_seq);
  EXPECT_EQ(h.core.gate_pose(s), GateVerdict::kPass);
  EXPECT_EQ(h.core.gate_pose(h.ts_of(h.start_seq + 3)), GateVerdict::kPass);
  EXPECT_EQ(h.core.gate_pose(std::nextafter(s, 1e9)), GateVerdict::kNotInTable);
  EXPECT_EQ(h.core.gate_pose(s + 0.001), GateVerdict::kNotInTable);
}

TEST(SessionCoreGate, StampBeforeSIsRejected)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  EXPECT_EQ(h.core.gate_pose(h.ts_of(h.start_seq - 1)), GateVerdict::kBeforeStart);
  EXPECT_EQ(h.core.gate_pose(h.ts_of(h.start_seq - 10)), GateVerdict::kBeforeStart);
}

TEST(SessionCoreGate, NotLiveIsRejected)
{
  Harness h;
  ASSERT_TRUE(h.reach(State::kConfirming));
  EXPECT_EQ(h.core.gate_pose(h.ts_of(h.start_seq)), GateVerdict::kNotLive);
}

TEST(SessionCoreGate, OldRunStampAfterStream3RestartIsRejected)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.run(1 * kSec);
  const double old_stamp = h.last_ts;  // about 51.3 s on the old RIO clock
  // RIO reboot: clock and triggerSeq start again; the old stamps are larger than the new ones.
  h.rio_t0 = 0.5 - static_cast<double>(h.tick) * h.period_s;
  h.trig_seq = -1;
  h.core.on_stream3_restart(h.now);
  h.restart_rio(0x2222);
  ASSERT_TRUE(h.go_live(5 * kSec));
  ASSERT_LT(h.ts_of(h.start_seq), old_stamp);
  EXPECT_EQ(h.core.gate_pose(old_stamp), GateVerdict::kNotInTable);
  EXPECT_EQ(h.core.gate_pose(h.last_ts), GateVerdict::kPass);
}

TEST(SessionCoreGate, RepeatedTriggerSeqIsIgnored)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.core.on_trigger(h.trig_seq, 999.0);
  EXPECT_EQ(h.core.gate_pose(999.0), GateVerdict::kNotInTable);
}

TEST(SessionCoreGate, CountsByVerdict)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.core.count_gate(GateVerdict::kPass);
  h.core.count_gate(GateVerdict::kPass);
  h.core.count_gate(GateVerdict::kNotLive);
  h.core.count_gate(GateVerdict::kNotInTable);
  h.core.count_gate(GateVerdict::kNotInTable);
  h.core.count_gate(GateVerdict::kNotInTable);
  h.core.count_gate(GateVerdict::kBeforeStart);
  const auto & c = h.core.counters();
  EXPECT_EQ(c.gate_pass, 2);
  EXPECT_EQ(c.gate_not_live, 1);
  EXPECT_EQ(c.gate_not_in_table, 3);
  EXPECT_EQ(c.gate_before_start, 1);
}

TEST(SessionCoreGate, FaultWhileLiveDoesNotCloseTheGate)
{
  // Driving path unaffected: with a session fault and a ring fault active, LIVE holds, triggers
  // keep entering the table and poses keep passing.
  Harness h;
  h.tav_mode = TavMode::kNotFound;
  ASSERT_TRUE(h.run_until([&] {return h.core.failures() == 3;}, 10 * kSec));
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.go_live(10 * kSec));
  h.core.set_ring_fault(Fault::kRingFull);
  ASSERT_EQ(h.core.session_fault(), Fault::kFailures);
  for (int i = 0; i < 5; ++i) {
    h.run(1 * kSec);
    ASSERT_EQ(h.st(), State::kLive);
    EXPECT_EQ(h.core.gate_pose(h.last_ts), GateVerdict::kPass);
  }
}

// ------------------------------------------------------------------------------------------
// Rows, ids, config
// ------------------------------------------------------------------------------------------
TEST(SessionCore, RowsCarryStateAndEchoFields)
{
  Harness h;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().starts == 1;}, 1 * kSec));
  EXPECT_EQ(h.orin(orin_idx::kVersion), 1);
  EXPECT_EQ(h.orin(orin_idx::kState), static_cast<std::int64_t>(State::kRequesting));
  EXPECT_EQ(h.orin(orin_idx::kReqN), 1);
  EXPECT_EQ(h.orin(orin_idx::kOrinSid), static_cast<std::int64_t>(h.core.orin_sid()));
  EXPECT_EQ(h.orin(orin_idx::kEchoRioSid), h.rio_sid);
  EXPECT_EQ(h.orin(orin_idx::kEchoRioHb), h.rio_hb);
  EXPECT_EQ(h.orin(orin_idx::kTavslamInstance), 0x7777);
  EXPECT_EQ(h.orin(orin_idx::kTavslamCamMask), 3 | (1 << 8));
  EXPECT_EQ(h.orin(orin_idx::kLiveStartSeq), -1);
  const auto & s = h.core.spine_row();
  EXPECT_EQ(s.state, static_cast<std::uint32_t>(State::kRequesting));
  EXPECT_EQ(s.node_instance, 9u);
  EXPECT_EQ(s.rio_sid, static_cast<std::uint64_t>(h.rio_sid));
  EXPECT_EQ(s.orin_sid, h.core.orin_sid());
  EXPECT_EQ(s.for_tavslam_instance, 0x7777u);
  EXPECT_EQ(s.echo_tavslam_counter, h.tav_counter);
  EXPECT_EQ(s.pause_k, 2);
  EXPECT_EQ(s.session_n, 0);  // no pending start yet
  EXPECT_EQ(s.start_seq, -1);
  EXPECT_EQ(s.live, 0);

  h.tav_mode = TavMode::kSilent;
  ASSERT_TRUE(h.until_state(State::kConfirming));
  EXPECT_EQ(s.session_n, 1);
  EXPECT_EQ(s.start_seq, h.start_seq);
  EXPECT_EQ(s.start_stamp_bits, static_cast<std::uint64_t>(h.start_bits));
  EXPECT_EQ(s.live, 0);
  EXPECT_EQ(h.orin(orin_idx::kLiveStartSeq), -1);
  EXPECT_EQ(h.orin(orin_idx::kLiveStartBits), 0);

  ASSERT_TRUE(h.until_state(State::kBackoff, 2 * kSec));
  EXPECT_EQ(h.orin(orin_idx::kReqN), 0);
  EXPECT_EQ(s.start_seq, -1);
  EXPECT_EQ(s.session_n, 0);
  EXPECT_EQ(s.start_stamp_bits, 0u);
  EXPECT_EQ(s.state, static_cast<std::uint32_t>(State::kBackoff));

  // Every change of content gets a new spine counter; an unchanged row keeps it.
  const auto c0 = s.counter;
  h.core.take_changed();
  h.core.advance(h.now);
  EXPECT_FALSE(h.core.take_changed());
  EXPECT_EQ(s.counter, c0);
}

TEST(SessionCore, OrinSidIsFreshNonzeroPerRequestAndSeeded)
{
  auto sids = [](std::uint64_t seed) {
      Config c;
      c.cap_per_minute = 16;
      Harness h(c, seed);
      h.tav_mode = TavMode::kNotFound;
      std::vector<std::uint64_t> v;
      for (int i = 1; i <= 5; ++i) {
        h.run_until([&] {return h.core.counters().starts == i;}, 30 * kSec);
        v.push_back(h.core.orin_sid());
      }
      return v;
    };
  const auto a = sids(42);
  ASSERT_EQ(a.size(), 5u);
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_NE(a[i], 0u);
    for (std::size_t j = 0; j < i; ++j) {
      EXPECT_NE(a[i], a[j]);
    }
  }
  EXPECT_EQ(sids(42), a);
  EXPECT_NE(sids(43), a);
}

TEST(SessionCore, ConfigValidation)
{
  EXPECT_TRUE(Config{}.valid());
  auto bad = [](auto mutate) {
      Config c;
      mutate(c);
      return !c.valid();
    };
  EXPECT_TRUE(bad([](Config & c) {c.t_hb_ns = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_to_ns = c.t_hb_ns;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_stable_ns = c.t_to_ns;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_stale_ns = -1;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_req_ns = kMaxDurationNs + 1;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_confirm_ns = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_bo0_ns = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_bo0_ns = c.t_bo_max_ns + 1;}));
  EXPECT_TRUE(bad([](Config & c) {c.t_fault_ns = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.cap_per_minute = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.cap_per_minute = kMaxCapPerMinute + 1;}));
  EXPECT_TRUE(bad([](Config & c) {c.fault_failures = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.gap_k = 0;}));
  EXPECT_TRUE(bad([](Config & c) {c.gap_k = 256;}));
  EXPECT_TRUE(bad([](Config & c) {c.trigger_period_s = 0.0;}));
  EXPECT_TRUE(bad([](Config & c) {c.trigger_period_s = std::nan("");}));
  EXPECT_FALSE(bad([](Config & c) {c.cap_per_minute = kMaxCapPerMinute; c.gap_k = 255;}));
  EXPECT_FALSE(bad([](Config & c) {c.t_bo0_ns = c.t_bo_max_ns = kMaxDurationNs;}));

  Config c;
  c.t_hb_ns = 0;
  c.gap_k = 7;
  SessionCore core(c, 1, 2);
  EXPECT_FALSE(core.config_valid());
  EXPECT_EQ(core.config().gap_k, 2);  // the defaults are used instead
  EXPECT_EQ(core.config().t_hb_ns, Config{}.t_hb_ns);
  SessionCore good(Config{}, 1, 2);
  EXPECT_TRUE(good.config_valid());
}

// ------------------------------------------------------------------------------------------
// No allocation after construction
// ------------------------------------------------------------------------------------------
TEST(SessionCore, NoAllocationInSteadyState)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  long calls = 0;
  int passes = 0;
  const long before = g_allocs.load();
  for (int i = 0; i < 10000; ++i) {
    h.step();  // advance + rows + triggers + react
    const GateVerdict v = h.core.gate_pose(h.last_ts);
    h.core.count_gate(v);
    passes += v == GateVerdict::kPass ? 1 : 0;
    h.core.take_changed();
    calls += 4;
  }
  const long after = g_allocs.load();
  EXPECT_EQ(after - before, 0);
  EXPECT_GE(calls, 10000);
  EXPECT_EQ(passes, 10000);
  EXPECT_EQ(h.st(), State::kLive);
  // A full failure/restart cycle allocates nothing either.
  const long b2 = g_allocs.load();
  h.core.on_stream3_restart(h.now);
  h.core.on_rio_absent(h.now);
  for (int i = 0; i < 2000; ++i) {
    h.step();
  }
  EXPECT_EQ(g_allocs.load() - b2, 0);
}

// Checker 2026-12-13 (two mutants survived): the T_stable boundary is exact, and the gate sees
// every entry of its history, the oldest included.
TEST(SessionCore, FailureCountResetsExactlyAtTStable)
{
  Harness h;
  h.tav_mode = TavMode::kNotFound;
  const auto f = h.core.counters().failures_total;
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().failures_total == f + 1;}, 30 * kSec));
  h.tav_mode = TavMode::kFound;
  ASSERT_TRUE(h.until_state(State::kLive, 15 * kSec));
  const std::int64_t t_live = h.now;
  ASSERT_EQ(h.core.failures(), 1);
  h.run(h.cfg.t_stable_ns - kStep);
  ASSERT_EQ(h.core.state(), State::kLive);
  ASSERT_EQ(h.now - t_live, h.cfg.t_stable_ns - kStep);
  EXPECT_EQ(h.core.failures(), 1) << "reset before T_stable";
  h.step();
  ASSERT_EQ(h.now - t_live, h.cfg.t_stable_ns);
  EXPECT_EQ(h.core.failures(), 0) << "not reset at exactly T_stable";
}

TEST(SessionCoreGate, OldestHistoryEntryStillPasses)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.run(6 * kSec);  // over 256 triggers after S: the whole history is this session's
  ASSERT_EQ(h.core.state(), State::kLive);
  const std::int64_t oldest = h.trig_seq - static_cast<std::int64_t>(kHistorySize) + 1;
  ASSERT_GT(oldest, h.start_seq);
  EXPECT_EQ(h.core.gate_pose(h.ts_of(oldest)), GateVerdict::kPass);
  EXPECT_EQ(h.core.gate_pose(h.ts_of(oldest - 1)), GateVerdict::kNotInTable);
}

// Hardware check 2026-12-14: a restarted TavSLAM reused its instance id (fixed seed); its counter
// started again from 1 and the core ignored every row as "lower", so it stayed NOT_READY. A lower
// counter under the same instance is now a restart.
TEST(SessionCore, TavslamRestartWithTheSameInstanceIdIsARestart)
{
  Harness h;
  ASSERT_TRUE(h.go_live());
  h.run(11 * kSec);  // past T_stable: the end of this session is not a failure
  const auto restarts = h.core.counters().tavslam_restarts;
  const auto lives = h.core.counters().lives;
  h.tav_counter = 0;  // same tavslam_instance, counter from the start again
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().tavslam_restarts == restarts + 1;},
    1 * kSec));
  EXPECT_NE(h.core.state(), State::kLive);
  ASSERT_TRUE(h.run_until([&] {return h.core.counters().lives == lives + 1;}, 10 * kSec))
    << "never LIVE again after a restart with the same instance id";
  EXPECT_EQ(h.core.failures(), 0);
}

TEST(SessionCore, NewTavslamInstanceIsARestartEvenWhenItsCounterIsHigher)
{
  // The instance-id check on its own: the new instance's counter does not go backwards, so only
  // the changed tavslam_instance can show the restart (mutation M12).
  Harness h;
  ASSERT_TRUE(h.reach(State::kWaitRio));
  const auto restarts = h.core.counters().tavslam_restarts;
  h.tav_instance = 0x8888;
  h.tav_counter += 100;
  h.send_tav(false);
  EXPECT_EQ(h.core.counters().tavslam_restarts, restarts + 1);
  EXPECT_EQ(h.st(), State::kNotReady);  // the new instance only seeds
}
