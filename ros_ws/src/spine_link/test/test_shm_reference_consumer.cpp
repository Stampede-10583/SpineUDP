// Tests for spine_link/shm_reference_consumer.hpp over real POSIX shm regions (unique names per
// test, unlinked after). Producers run in-process; time is injected.
// Uses session_rows.hpp (B1) and ring_records.hpp (lead) as they are; constants are not restated.
#include <gtest/gtest.h>

#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>

#include "spine_link/shm_reference_consumer.hpp"

namespace
{
std::atomic<std::uint64_t> g_allocs{0};
}  // namespace

[[gnu::noinline]] void * operator new(std::size_t n)
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void * p = std::malloc(n == 0 ? 1 : n)) {
    return p;
  }
  throw std::bad_alloc();
}
[[gnu::noinline]] void * operator new[](std::size_t n) {return ::operator new(n);}
[[gnu::noinline]] void * operator new(std::size_t n, const std::nothrow_t &) noexcept
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n == 0 ? 1 : n);
}
[[gnu::noinline]] void * operator new[](std::size_t n, const std::nothrow_t &) noexcept
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n == 0 ? 1 : n);
}
[[gnu::noinline]] void operator delete(void * p) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete(void * p, std::size_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p, std::size_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete(void * p, const std::nothrow_t &) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p, const std::nothrow_t &) noexcept {std::free(p);}

namespace
{
using namespace spine;
using namespace spine::shm;
namespace ses = spine::session;

constexpr std::int64_t kMs = 1'000'000;
constexpr std::uint32_t kDataSlot =
  static_cast<std::uint32_t>(kSlotHeaderBytes + ring::kDataSlotPayload);
constexpr std::uint32_t kSessionSlot =
  static_cast<std::uint32_t>(kSlotHeaderBytes + ring::kSessionSlotPayload);

struct Recorder
{
  using RC = ReferenceConsumer<Recorder>;
  std::vector<std::int64_t> trigger_seqs;
  std::vector<std::uint64_t> trigger_bits;
  std::vector<std::int64_t> raw_seqs;
  std::vector<std::uint64_t> raw_ts_bits;
  std::vector<std::uint64_t> row_counters;
  std::uint64_t stream3 = 0;
  std::uint64_t gaps = 0;
  std::uint64_t reopen_gaps = 0;
  ReadResult last_gap{};
  RC::Ring last_gap_ring = RC::Ring::kData;

  void on_stream3(const protocol::TriggerPacket &) {++stream3;}
  void on_trigger(std::int64_t seq, double ts)
  {
    trigger_seqs.push_back(seq);
    trigger_bits.push_back(std::bit_cast<std::uint64_t>(ts));
  }
  void on_stream4(const protocol::RawOdometryPacket & p)
  {
    raw_seqs.push_back(p.seq);
    raw_ts_bits.push_back(std::bit_cast<std::uint64_t>(p.sample_ts));
  }
  void on_session_row(const ses::SpineSessionRow & r) {row_counters.push_back(r.counter);}
  void on_gap(RC::Ring which, const ReadResult & r, bool reopen)
  {
    ++gaps;
    reopen_gaps += reopen ? 1u : 0u;
    last_gap = r;
    last_gap_ring = which;
  }
  void reserve()
  {
    trigger_seqs.reserve(100000);
    trigger_bits.reserve(100000);
    raw_seqs.reserve(100000);
    raw_ts_bits.reserve(100000);
    row_counters.reserve(100000);
  }
};

// A producer side for one ring: owns the name, a region and a Producer.
struct ProdRing
{
  ProdRing(const char * n, std::uint32_t slot, std::uint32_t cap, std::uint64_t session)
  {
    std::snprintf(name, sizeof(name), "%s", n);
    ShmRegion::unlink(name);
    EXPECT_TRUE(region.create_or_open(name, RingView::bytes_for(slot, cap)));
    EXPECT_EQ(view.init(region.data(), region.size(), slot, cap), RingView::Status::kOk);
    prod = new Producer(view, ProducerConfig{500 * kMs});
    EXPECT_TRUE(prod->begin(session, 0));
  }
  ~ProdRing()
  {
    delete prod;
    ShmRegion::unlink(name);
  }
  ProdRing(const ProdRing &) = delete;
  ProdRing & operator=(const ProdRing &) = delete;
  char name[64];
  ShmRegion region;
  RingView view;
  Producer * prod = nullptr;
};

struct Names
{
  Names()
  {
    static int n = 0;
    ++n;
    std::snprintf(data, sizeof(data), "/spine.test.rc.%d.%d.data", static_cast<int>(::getpid()), n);
    std::snprintf(session, sizeof(session), "/spine.test.rc.%d.%d.session",
      static_cast<int>(::getpid()), n);
  }
  ReferenceConsumerConfig cfg() const
  {
    ReferenceConsumerConfig c;
    c.data_name = data;
    c.session_name = session;
    return c;
  }
  char data[80];
  char session[80];
};

double ts_of(std::int64_t seq) {return 1000.0 + static_cast<double>(seq) / 60.0;}

WriteResult put_raw(Producer & p, std::int64_t seq, std::int64_t now)
{
  protocol::RawOdometryPacket pk;
  pk.seq = seq;
  pk.sample_ts = 500.0 + static_cast<double>(seq) * 0.005;
  std::uint8_t b[protocol::raw_size(4)];
  protocol::encode_raw_odometry(b, pk, 4);
  return p.write(ring::kStream4, b, static_cast<std::uint16_t>(sizeof(b)), now);
}

// Stream 3 packet whose newest trigger is `newest` (entries newest..newest-4, -1 below 0).
WriteResult put_trig(Producer & p, std::int64_t pkt_seq, std::int64_t newest, std::int64_t now)
{
  protocol::TriggerPacket t;
  t.packet_seq = pkt_seq;
  for (std::size_t i = 0; i < protocol::kTrigEntryCount; ++i) {
    const std::int64_t s = newest - static_cast<std::int64_t>(i);
    if (s >= 0) {
      t.entries[i].trigger_seq = s;
      t.entries[i].timestamp = ts_of(s);
    }
  }
  std::uint8_t b[protocol::kTrigSize];
  protocol::encode_trigger(b, t);
  return p.write(ring::kStream3, b, static_cast<std::uint16_t>(sizeof(b)), now);
}

WriteResult put_row(Producer & p, std::uint64_t counter, std::int64_t now)
{
  ses::SpineSessionRow r;
  r.counter = counter;
  r.node_instance = 9;
  std::uint8_t b[ses::kSpineRowSize];
  EXPECT_TRUE(ses::encode_spine_session_row(r, b, sizeof(b)));
  return p.write(ring::kSpineSessionRow, b, static_cast<std::uint16_t>(sizeof(b)), now);
}

using RC = Recorder::RC;

// ------------------------------------------------------------------------------------------
TEST(ShmReferenceConsumer, DefaultsAreTheProductionRingNames)
{
  ReferenceConsumerConfig c;
  EXPECT_STREQ(c.data_name, "/spine.data");
  EXPECT_STREQ(c.session_name, "/spine.session");
}

// Hardware check 2026-12-14: a fixed default seed made every restarted consumer reuse its ids.
TEST(ShmReferenceConsumer, DefaultSeedIsRandomSoRestartsDrawNewIds)
{
  EXPECT_EQ(ReferenceConsumerConfig{}.seed, 0u) << "0 = random per construction";
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  std::uint64_t first = 0;
  {
    Recorder rec;
    RC rc(rec, n.cfg());
    rc.poll(0);
    ASSERT_TRUE(rc.attached(RC::Ring::kData));
    first = data.view.header()->consumer_session.load();
  }
  Recorder rec2;
  RC rc2(rec2, n.cfg());
  rc2.poll(0);
  ASSERT_TRUE(rc2.attached(RC::Ring::kData));
  EXPECT_NE(data.view.header()->consumer_session.load(), first);
  EXPECT_NE(first, 0u);
}

TEST(ShmReferenceConsumer, WaitsQuietlyAndRetriesAtTheRetryIntervalWhileNoRingExists)
{
  Names n;
  Recorder rec;
  RC rc(rec, n.cfg());
  for (std::int64_t t = 0; t < 1000 * kMs; t += kMs) {
    EXPECT_EQ(rc.poll(t), 0u);
  }
  EXPECT_FALSE(rc.attached(RC::Ring::kData));
  EXPECT_EQ(rc.open_attempts(RC::Ring::kData), 10u);  // every 100 ms, not every poll
  EXPECT_EQ(rc.request_n(), 0);
  EXPECT_EQ(rec.gaps, 0u);
}

TEST(ShmReferenceConsumer, DecodesStream4AndStream3AndDeliversEachTriggerOnceOldestFirst)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  ASSERT_TRUE(rc.attached(RC::Ring::kData));
  ASSERT_TRUE(rc.attached(RC::Ring::kSession));
  ASSERT_EQ(put_raw(*data.prod, 7, 0), WriteResult::kWritten);
  ASSERT_EQ(put_trig(*data.prod, 1, 2, 0), WriteResult::kWritten);  // triggers 0,1,2
  ASSERT_EQ(put_trig(*data.prod, 2, 2, 0), WriteResult::kWritten);  // duplicate
  ASSERT_EQ(put_trig(*data.prod, 3, 4, 0), WriteResult::kWritten);  // 3,4 new
  ASSERT_EQ(put_raw(*data.prod, 8, 0), WriteResult::kWritten);
  EXPECT_EQ(rc.poll(kMs), 5u);
  EXPECT_EQ(rec.raw_seqs, (std::vector<std::int64_t>{7, 8}));
  EXPECT_EQ(rec.raw_ts_bits[0], std::bit_cast<std::uint64_t>(500.0 + 7 * 0.005));
  EXPECT_EQ(rec.trigger_seqs, (std::vector<std::int64_t>{0, 1, 2, 3, 4}));
  for (std::size_t i = 0; i < rec.trigger_seqs.size(); ++i) {
    EXPECT_EQ(rec.trigger_bits[i], std::bit_cast<std::uint64_t>(ts_of(rec.trigger_seqs[i])));
  }
  EXPECT_EQ(rec.stream3, 3u);
  EXPECT_EQ(rc.stream4_records(), 2u);
  EXPECT_EQ(rc.raw_seq_gaps(), 0u);
  EXPECT_EQ(rc.request_n(), 0);
}

TEST(ShmReferenceConsumer, SessionRingDeliversOnlyTheNewestRow)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  for (std::uint64_t c = 1; c <= 3; ++c) {
    ASSERT_EQ(put_row(*sess.prod, c, 0), WriteResult::kWritten);
  }
  rc.poll(kMs);
  EXPECT_EQ(rec.row_counters, (std::vector<std::uint64_t>{3}));
  rc.poll(2 * kMs);
  EXPECT_EQ(rec.row_counters.size(), 1u);
  EXPECT_EQ(rc.session_rows(), 1u);
}

TEST(ShmReferenceConsumer, DataRingGapResetsStreamStateAndRaisesRequestNWithRingResync)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 4, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  std::int64_t seq = 0;
  for (; seq < 4; ++seq) {
    ASSERT_EQ(put_raw(*data.prod, seq, 0), WriteResult::kWritten);
  }
  ASSERT_EQ(put_raw(*data.prod, seq++, 0), WriteResult::kFull);
  ASSERT_EQ(put_raw(*data.prod, seq++, 0), WriteResult::kFull);
  ASSERT_EQ(put_trig(*data.prod, 1, 3, 0), WriteResult::kFull);
  rc.poll(kMs);  // drains 0..3
  ASSERT_EQ(put_raw(*data.prod, seq++, 2 * kMs), WriteResult::kWritten);  // seq 6 after resume
  rc.poll(3 * kMs);
  EXPECT_EQ(rec.gaps, 1u);
  EXPECT_EQ(rec.last_gap.lost, 3u);
  EXPECT_EQ(rec.last_gap.lost_by_type[ring::kStream4], 2u);
  EXPECT_EQ(rec.last_gap.lost_by_type[ring::kStream3], 1u);
  EXPECT_EQ(rc.request_n(), 1);
  EXPECT_EQ(rc.request_reason(), ses::kRequestReasonRingResync);
  EXPECT_EQ(rc.request_reason(), 5u);
  EXPECT_EQ(rec.raw_seqs, (std::vector<std::int64_t>{0, 1, 2, 3, 6}));
  EXPECT_EQ(rc.raw_seq_gaps(), 0u);  // the jump 3 -> 6 is the announced gap, not UDP loss
  EXPECT_EQ(rc.lost(RC::Ring::kData), 3u);
  ses::TavslamStatusRow row;
  rc.fill_status(row);
  EXPECT_EQ(row.request_n, 1);
  EXPECT_EQ(row.request_reason, 5u);
  // Without a ring gap, a Stream 4 seq jump is counted as upstream loss.
  ASSERT_EQ(put_raw(*data.prod, 9, 4 * kMs), WriteResult::kWritten);
  rc.poll(5 * kMs);
  EXPECT_EQ(rc.raw_seq_gaps(), 1u);
  EXPECT_EQ(rc.request_n(), 1);
}

TEST(ShmReferenceConsumer, TriggerStateIsResetByAGap)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 4, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  ASSERT_EQ(put_trig(*data.prod, 1, 20, 0), WriteResult::kWritten);
  rc.poll(kMs);
  ASSERT_EQ(rec.trigger_seqs.back(), 20);
  // A gap, then the RIO restarted meanwhile: triggers restart at 0 with earlier stamps.
  for (int i = 0; i < 5; ++i) {
    put_raw(*data.prod, i, kMs);
  }
  rc.poll(2 * kMs);
  ASSERT_EQ(put_trig(*data.prod, 2, 1, 3 * kMs), WriteResult::kWritten);
  rc.poll(4 * kMs);
  EXPECT_EQ(rec.gaps, 1u);
  EXPECT_EQ(rec.trigger_seqs.back(), 1);
  EXPECT_EQ(rc.trigger_restarts(), 0u);  // stream state was already reset by the gap
}

TEST(ShmReferenceConsumer, RioRestartInStream3IsDetectedWithoutARingGap)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  ASSERT_EQ(put_trig(*data.prod, 1, 20, 0), WriteResult::kWritten);
  ASSERT_EQ(put_trig(*data.prod, 2, 1, 0), WriteResult::kWritten);  // new RIO run: 0, 1
  rc.poll(kMs);
  EXPECT_EQ(rc.trigger_restarts(), 1u);
  EXPECT_EQ(rec.gaps, 0u);
  ASSERT_GE(rec.trigger_seqs.size(), 2u);
  EXPECT_EQ(rec.trigger_seqs[rec.trigger_seqs.size() - 2], 0);
  EXPECT_EQ(rec.trigger_seqs.back(), 1);
}

TEST(ShmReferenceConsumer, ProducerRestartIsAGap)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  ASSERT_EQ(put_raw(*data.prod, 1, 0), WriteResult::kWritten);
  rc.poll(kMs);
  Producer p2(data.view, ProducerConfig{500 * kMs});
  ASSERT_TRUE(p2.begin(99, 2 * kMs));
  rc.poll(3 * kMs);
  EXPECT_EQ(rec.gaps, 1u);
  EXPECT_EQ(rec.last_gap.cause, ResyncCause::kProducerRestart);
  EXPECT_EQ(rc.request_n(), 1);
  ASSERT_EQ(put_raw(p2, 50, 4 * kMs), WriteResult::kWritten);
  rc.poll(5 * kMs);
  EXPECT_EQ(rec.raw_seqs.back(), 50);
  EXPECT_EQ(rc.raw_seq_gaps(), 0u);
}

TEST(ShmReferenceConsumer, StaleProducerMakesItReopenARecreatedName)
{
  Names n;
  Recorder rec;
  RC rc(rec, n.cfg());
  auto * data = new ProdRing(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  rc.poll(0);
  ASSERT_TRUE(rc.attached(RC::Ring::kData));
  // The data producer dies; its name is unlinked and created again by a new producer.
  delete data;
  ProdRing data2(n.data, kDataSlot, 64, 21);
  std::int64_t t = 0;
  for (; t <= 600 * kMs; t += 10 * kMs) {
    sess.prod->heartbeat(t);  // the session producer stays alive
    rc.poll(t);
  }
  EXPECT_EQ(rc.reopens(RC::Ring::kData), 1u);
  EXPECT_EQ(rc.reopens(RC::Ring::kSession), 0u);
  EXPECT_EQ(rec.reopen_gaps, 1u);
  EXPECT_EQ(rec.last_gap_ring, RC::Ring::kData);
  EXPECT_EQ(rc.request_n(), 1);
  EXPECT_EQ(rc.request_reason(), 5u);
  ASSERT_TRUE(rc.attached(RC::Ring::kData));
  ASSERT_EQ(put_raw(*data2.prod, 3, t), WriteResult::kWritten);
  rc.poll(t + kMs);
  EXPECT_EQ(rec.raw_seqs.back(), 3);
}

TEST(ShmReferenceConsumer, ADeadProducerDoesNotRaiseRequestNOverAndOver)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  for (std::int64_t t = 0; t <= 5000 * kMs; t += 10 * kMs) {
    rc.poll(t);  // neither producer heartbeats: both stale, names still there
    if (t >= 600 * kMs) {
      // Latched on EVERY poll once stale, not only on polls that happen to detect it again
      // (review 2026-12-13: it used to clear on the poll after each reattach).
      ASSERT_EQ(rc.fault(RC::Ring::kData), RingFault::kStaleProducer) << t;
    }
  }
  EXPECT_EQ(rc.request_n(), 0);
  EXPECT_EQ(rc.fault(RC::Ring::kData), RingFault::kStaleProducer);
  for (std::int64_t t = 5001 * kMs; t <= 5600 * kMs; t += 10 * kMs) {
    data.prod->heartbeat(t);
    rc.poll(t);
  }
  // It came back under the same session with nothing written while it was down: no gap.
  EXPECT_EQ(rc.fault(RC::Ring::kData), RingFault::kNone);
  EXPECT_EQ(rc.request_n(), 0);
  EXPECT_TRUE(rc.attached(RC::Ring::kData));
}

TEST(ShmReferenceConsumer, VersionMismatchIsReportedAndNothingIsAttached)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, 64, 16, 12);  // session slots too small for a SpineSessionRow
  data.view.header()->version.store(2);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  EXPECT_FALSE(rc.attached(RC::Ring::kData));
  EXPECT_EQ(rc.fault(RC::Ring::kData), RingFault::kVersion);
  EXPECT_EQ(data.view.header()->consumer_session.load(), 0u);
  EXPECT_FALSE(rc.attached(RC::Ring::kSession));
  EXPECT_EQ(rc.fault(RC::Ring::kSession), RingFault::kVersion);
  EXPECT_EQ(sess.view.header()->consumer_session.load(), 0u);
}

TEST(ShmReferenceConsumer, BadDatagramsAndUnknownTypesAreCounted)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  rc.poll(0);
  std::uint8_t b[200] = {};
  ASSERT_EQ(data.prod->write(ring::kStream4, b, 100, 0), WriteResult::kWritten);
  ASSERT_EQ(data.prod->write(ring::kStream3, b, 87, 0), WriteResult::kWritten);
  ASSERT_EQ(data.prod->write(7, b, 10, 0), WriteResult::kWritten);
  ASSERT_EQ(sess.prod->write(ring::kSpineSessionRow, b, 88, 0), WriteResult::kWritten);  // v0
  rc.poll(kMs);
  EXPECT_EQ(rc.decode_errors(), 3u);
  EXPECT_EQ(rc.unknown_types(), 1u);
  EXPECT_TRUE(rec.raw_seqs.empty());
  EXPECT_TRUE(rec.row_counters.empty());
}

TEST(ShmReferenceConsumer, HeartbeatKeepsTheProducersFromJudgingItStale)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  RC rc(rec, n.cfg());
  for (std::int64_t t = 0; t <= 3000 * kMs; t += 5 * kMs) {
    data.prod->heartbeat(t);
    sess.prod->heartbeat(t);
    rc.poll(t);
    if (t > 0 && t % (50 * kMs) == 0) {
      ASSERT_EQ(put_raw(*data.prod, t / (50 * kMs), t), WriteResult::kWritten) << t;
    }
  }
  rc.poll(3001 * kMs);
  EXPECT_EQ(data.prod->fault(), RingFault::kNone);
  EXPECT_EQ(rc.request_n(), 0);
  EXPECT_EQ(rec.raw_seqs.size(), 60u);
}

TEST(ShmReferenceConsumer, NoAllocationWhilePolling)
{
  Names n;
  ProdRing data(n.data, kDataSlot, 64, 11);
  ProdRing sess(n.session, kSessionSlot, 16, 12);
  Recorder rec;
  rec.reserve();
  RC rc(rec, n.cfg());
  rc.poll(0);
  const std::uint64_t before = g_allocs.load();
  std::int64_t trig = 0;
  for (std::int64_t i = 1; i <= 10000; ++i) {
    const std::int64_t t = i * kMs;
    data.prod->heartbeat(t);
    sess.prod->heartbeat(t);
    put_raw(*data.prod, i, t);
    if (i % 3 == 0) {
      put_trig(*data.prod, i, ++trig, t);
    }
    if (i % 10 == 0) {
      put_row(*sess.prod, static_cast<std::uint64_t>(i), t);
    }
    rc.poll(t);
  }
  EXPECT_EQ(g_allocs.load() - before, 0u);
  EXPECT_EQ(rec.raw_seqs.size(), 10000u);
  EXPECT_EQ(rec.trigger_seqs.size(), static_cast<std::size_t>(trig + 1));  // 0 .. trig
  EXPECT_EQ(rc.request_n(), 0);
}

}  // namespace
