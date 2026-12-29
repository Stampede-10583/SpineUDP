// Tests for spine_link/shm_ring.hpp: the SPSC shared-memory ring (docs/shm-ring.md, option 1).
// Time is injected (int64 ns); nothing here reads a clock except the fork/thread tests' deadline.
#include <gtest/gtest.h>

#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <thread>

#include "spine_link/shm_ring.hpp"

// ------------------------------------------------------------------------------------------
// Global allocation counter (for the zero-allocation test)
// ------------------------------------------------------------------------------------------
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
[[gnu::noinline]] void * operator new(std::size_t n, std::align_val_t a)
{
  g_allocs.fetch_add(1, std::memory_order_relaxed);
  const std::size_t al = static_cast<std::size_t>(a);
  if (void * p = std::aligned_alloc(al, ((n + al - 1) / al) * al)) {
    return p;
  }
  throw std::bad_alloc();
}
[[gnu::noinline]] void * operator new[](std::size_t n, std::align_val_t a) {return ::operator new(n, a);}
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
[[gnu::noinline]] void operator delete(void * p, const std::nothrow_t &) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p, const std::nothrow_t &) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete(void * p) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete(void * p, std::size_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p, std::size_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete(void * p, std::align_val_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p, std::align_val_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete(void * p, std::size_t, std::align_val_t) noexcept {std::free(p);}
[[gnu::noinline]] void operator delete[](void * p, std::size_t, std::align_val_t) noexcept {std::free(p);}

namespace
{
using namespace spine::shm;

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kTo = 500 * kMs;
constexpr std::uint16_t kPayLen = 64;

// Payload: seq u64 | filler | FNV-1a checksum of bytes 0..55 at 56.
std::uint64_t fnv(const std::uint8_t * p, std::size_t n)
{
  std::uint64_t h = 1469598103934665603ULL;
  for (std::size_t i = 0; i < n; ++i) {
    h = (h ^ p[i]) * 1099511628211ULL;
  }
  return h;
}
void make_payload(std::uint64_t seq, std::uint8_t * p)
{
  detail::store_le64(p, seq);
  for (std::size_t i = 8; i < 56; ++i) {
    p[i] = static_cast<std::uint8_t>(seq * 131u + i);
  }
  detail::store_le64(p + 56, fnv(p, 56));
}
bool payload_ok(const std::uint8_t * p, std::uint16_t len)
{
  return len == kPayLen && detail::load_le64(p + 56) == fnv(p, 56);
}
std::uint64_t payload_seq(const std::uint8_t * p) {return detail::load_le64(p);}

// 64-byte aligned heap memory for one ring (allocated before any allocation window).
struct Mem
{
  explicit Mem(std::size_t n)
  : bytes(n), p(static_cast<std::uint8_t *>(::operator new(n, std::align_val_t{4096})))
  {
    std::memset(p, 0, n);
  }
  ~Mem() {::operator delete(p, std::align_val_t{4096});}
  Mem(const Mem &) = delete;
  Mem & operator=(const Mem &) = delete;
  std::size_t bytes;
  std::uint8_t * p;
};

// One ring with a producer and a consumer, attached at t = 0.
struct Rig
{
  explicit Rig(std::uint32_t cap = 8, std::uint32_t slot = 96)
  : mem(RingView::bytes_for(slot, cap))
  {
    EXPECT_EQ(view.init(mem.p, mem.bytes, slot, cap), RingView::Status::kOk);
    prod = new Producer(view, ProducerConfig{kTo});
    cons = new Consumer(mem.p, mem.bytes, ConsumerConfig{kTo});
    EXPECT_TRUE(prod->begin(0x1111, 0));
    EXPECT_EQ(cons->attach(0x2222, 0), AttachResult::kOk);
  }
  ~Rig()
  {
    delete prod;
    delete cons;
  }
  Rig(const Rig &) = delete;
  Rig & operator=(const Rig &) = delete;

  WriteResult put(std::uint64_t seq, std::int64_t now = 0, std::uint16_t type = 0)
  {
    std::uint8_t b[kPayLen];
    make_payload(seq, b);
    return prod->write(type, b, kPayLen, now);
  }
  // Reads one; returns the status and, for a record, its payload seq.
  ReadResult get(std::uint64_t & seq)
  {
    std::uint8_t b[256];
    std::uint16_t type = 0;
    std::uint16_t len = 0;
    ReadResult r = cons->read(b, sizeof(b), type, len);
    if (r.status == ReadStatus::kRecord) {
      EXPECT_TRUE(payload_ok(b, len));
      seq = payload_seq(b);
      last_type = type;
    }
    return r;
  }
  RingHeader & h() {return *view.header();}

  Mem mem;
  RingView view;
  Producer * prod = nullptr;
  Consumer * cons = nullptr;
  std::uint16_t last_type = 0;
};

// ------------------------------------------------------------------------------------------
TEST(ShmRing, HeaderAndSlotLayoutArePinned)
{
  EXPECT_EQ(kHeaderBytes, 4096u);
  EXPECT_EQ(kSlotHeaderBytes, 24u);
  EXPECT_EQ(kSlotOffType, 0u);
  EXPECT_EQ(kSlotOffLen, 2u);
  EXPECT_EQ(kSlotOffEpoch, 4u);
  EXPECT_EQ(kSlotOffSession, 8u);
  EXPECT_EQ(kSlotOffIndex, 16u);
  const char m[9] = "SPINERNG";
  std::uint8_t b[8];
  detail::store_le64(b, kMagic);
  EXPECT_EQ(std::memcmp(b, m, 8), 0);
  EXPECT_EQ(static_cast<std::uint32_t>(RingFault::kFull), 10u);
  EXPECT_EQ(static_cast<std::uint32_t>(RingFault::kStaleConsumer), 11u);
  EXPECT_EQ(static_cast<std::uint32_t>(RingFault::kVersion), 12u);
  EXPECT_EQ(static_cast<std::uint32_t>(RingFault::kStaleProducer), 13u);

  // A written slot carries its header little-endian at the pinned offsets.
  Rig r(8);
  std::uint8_t p[3] = {7, 8, 9};
  ASSERT_EQ(r.prod->write(0x0304, p, 3, 0), WriteResult::kWritten);
  const std::uint8_t * s = r.view.slot(0);
  EXPECT_EQ(s[0], 0x04);
  EXPECT_EQ(s[1], 0x03);
  EXPECT_EQ(detail::load_le16(s + kSlotOffLen), 3u);
  EXPECT_EQ(detail::load_le32(s + kSlotOffEpoch), 0u);
  EXPECT_EQ(detail::load_le64(s + kSlotOffSession), 0x1111u);
  EXPECT_EQ(detail::load_le64(s + kSlotOffIndex), 0u);
  EXPECT_EQ(s[kSlotHeaderBytes + 2], 9);
}

TEST(ShmRing, GeometryAndSizeMath)
{
  static_assert(RingView::bytes_for(384, 2048) == 4096 + 384 * 2048);
  static_assert(RingView::geometry_ok(384, 2048));
  EXPECT_FALSE(RingView::geometry_ok(384, 1000));   // not a power of two
  EXPECT_FALSE(RingView::geometry_ok(384, 1));
  EXPECT_FALSE(RingView::geometry_ok(100, 64));     // not a multiple of 8
  EXPECT_FALSE(RingView::geometry_ok(24, 64));      // no payload room
  EXPECT_TRUE(RingView::geometry_ok(32, 2));
  Mem m(RingView::bytes_for(64, 8));
  RingView v;
  EXPECT_EQ(v.init(m.p, m.bytes - 1, 64, 8), RingView::Status::kBadArgs);
  EXPECT_EQ(v.init(m.p + 8, m.bytes - 8, 64, 8), RingView::Status::kBadArgs);  // misaligned
  EXPECT_EQ(v.init(m.p, m.bytes, 64, 8), RingView::Status::kOk);
  EXPECT_EQ(v.max_payload(), 40u);
}

TEST(ShmRing, InitReusesACompatibleHeaderAndReformatsOtherwise)
{
  Mem m(RingView::bytes_for(128, 16));
  RingView v;
  bool reused = true;
  ASSERT_EQ(v.init(m.p, m.bytes, 64, 16, &reused), RingView::Status::kOk);
  EXPECT_FALSE(reused);
  v.header()->consumer_session.store(77);
  v.header()->unwritten.store(5);
  ASSERT_EQ(v.init(m.p, m.bytes, 64, 16, &reused), RingView::Status::kOk);
  EXPECT_TRUE(reused);
  EXPECT_EQ(v.header()->consumer_session.load(), 77u);  // consumer line untouched
  EXPECT_EQ(v.header()->unwritten.load(), 5u);         // counters cumulative
  ASSERT_EQ(v.init(m.p, m.bytes, 128, 16, &reused), RingView::Status::kOk);
  EXPECT_FALSE(reused);
  EXPECT_EQ(v.header()->consumer_session.load(), 0u);
  EXPECT_EQ(v.header()->slot_size.load(), 128u);
}

TEST(ShmRing, NotAttachedIsCountedWritesNothingAndIsNotAFault)
{
  Mem m(RingView::bytes_for(96, 8));
  RingView v;
  ASSERT_EQ(v.init(m.p, m.bytes, 96, 8), RingView::Status::kOk);
  Producer p(v, ProducerConfig{kTo});
  std::uint8_t b[kPayLen] = {};
  EXPECT_EQ(p.write(0, b, kPayLen, 0), WriteResult::kNotBegun);
  ASSERT_TRUE(p.begin(42, 0));
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(p.write(0, b, kPayLen, i * 400 * kMs), WriteResult::kNotAttached);
  }
  EXPECT_EQ(v.header()->not_attached.load(), 5u);
  EXPECT_EQ(v.header()->head.load(), 0u);
  EXPECT_EQ(v.header()->written.load(), 0u);
  EXPECT_EQ(v.header()->unwritten.load(), 0u);
  EXPECT_EQ(p.fault(), RingFault::kNone);
  EXPECT_EQ(v.header()->fault.load(), 0u);
}

TEST(ShmRing, InOrderDeliveryOf100kRecordsAcrossWrap)
{
  Rig r(64);
  std::uint64_t next_w = 0;
  std::uint64_t next_r = 0;
  std::uint32_t burst = 1;
  while (next_r < 100000) {
    for (std::uint32_t i = 0; i < burst && next_w < 100000; ++i) {
      ASSERT_EQ(r.put(next_w), WriteResult::kWritten);
      ++next_w;
    }
    std::uint64_t seq = 0;
    while (r.get(seq).status == ReadStatus::kRecord) {
      ASSERT_EQ(seq, next_r);
      ++next_r;
    }
    burst = burst % 64 + 1;  // 1..64: every fill level, many wraps
  }
  EXPECT_EQ(r.h().written.load(), 100000u);
  EXPECT_EQ(r.h().unwritten.load(), 0u);
  EXPECT_EQ(r.cons->resyncs(), 0u);
}

TEST(ShmRing, FullRingLatchesFaultCountsUnwrittenAndOverwritesNothing)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 8; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  EXPECT_EQ(r.put(8), WriteResult::kFull);
  EXPECT_EQ(r.prod->fault(), RingFault::kFull);
  EXPECT_EQ(r.h().fault.load(), 10u);
  EXPECT_EQ(r.h().full_events.load(), 1u);
  for (std::uint64_t i = 9; i < 12; ++i) {
    EXPECT_EQ(r.put(i), WriteResult::kFull);
  }
  EXPECT_EQ(r.h().unwritten.load(), 4u);
  EXPECT_EQ(r.h().full_events.load(), 1u);  // one event per transition, not per record
  EXPECT_EQ(r.h().head.load(), 8u);
  // Nothing overwritten: the 8 records come back intact and in order.
  for (std::uint64_t i = 0; i < 8; ++i) {
    std::uint64_t seq = 99;
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
    EXPECT_EQ(seq, i);
  }
  std::uint64_t seq = 0;
  EXPECT_EQ(r.get(seq).status, ReadStatus::kEmpty);
  EXPECT_EQ(r.h().fault.load(), 10u);  // still latched until the producer sees the drain
}

TEST(ShmRing, DrainRaisesEpochAndConsumerSeesResyncWithExactLostThenDeliveryResumes)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 8; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  for (std::uint64_t i = 8; i < 13; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kFull);
  }
  std::uint64_t seq = 0;
  for (int i = 0; i < 8; ++i) {
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  }
  EXPECT_EQ(r.h().epoch.load(), 0u);
  ASSERT_EQ(r.put(13), WriteResult::kWritten);
  EXPECT_EQ(r.h().epoch.load(), 1u);
  EXPECT_EQ(r.h().fault.load(), 0u);
  EXPECT_EQ(r.prod->fault(), RingFault::kNone);
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.cause, ResyncCause::kEpochGap);
  EXPECT_EQ(g.lost, 5u);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 13u);
  EXPECT_EQ(r.h().unwritten.load(), 5u);  // cumulative, not reset by the resume

  // Second cycle: the gap reported is the delta, the header keeps the total.
  for (std::uint64_t i = 14; i < 22; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  ASSERT_EQ(r.put(22), WriteResult::kFull);
  ASSERT_EQ(r.put(23), WriteResult::kFull);
  for (int i = 0; i < 8; ++i) {
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  }
  ASSERT_EQ(r.put(24), WriteResult::kWritten);
  const ReadResult g2 = r.get(seq);
  ASSERT_EQ(g2.status, ReadStatus::kResync);
  EXPECT_EQ(g2.lost, 2u);
  EXPECT_EQ(r.h().unwritten.load(), 7u);
  EXPECT_EQ(r.h().full_events.load(), 2u);
  EXPECT_EQ(r.cons->lost_total(), 7u);
}

TEST(ShmRing, RecordAfterResumeIsNeverDeliveredAsConsecutiveWithRecordBeforeFull)
{
  // Pseudo-random bursts of writes and reads with frequent fulls. Invariant: two consecutive
  // kRecords always carry consecutive seq; any jump is preceded by a kResync whose lost count
  // equals the jump exactly.
  Rig r(16);
  std::uint64_t state = 12345;
  std::uint64_t seq_w = 0;
  std::uint64_t expect = 0;
  std::uint64_t pending_lost = 0;
  std::uint64_t gaps = 0;
  for (int round = 0; round < 20000; ++round) {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    const int writes = static_cast<int>((state >> 33) % 24);
    const int reads = static_cast<int>((state >> 45) % 24);
    for (int i = 0; i < writes; ++i) {
      r.put(seq_w++);
    }
    for (int i = 0; i < reads; ++i) {
      std::uint64_t seq = 0;
      const ReadResult g = r.get(seq);
      if (g.status == ReadStatus::kResync) {
        ASSERT_EQ(g.cause, ResyncCause::kEpochGap);
        pending_lost += g.lost;
        ++gaps;
      } else if (g.status == ReadStatus::kRecord) {
        ASSERT_EQ(seq, expect + pending_lost) << "round " << round;
        expect = seq + 1;
        pending_lost = 0;
      }
    }
  }
  EXPECT_GT(gaps, 100u);
  EXPECT_EQ(r.h().written.load() + r.h().unwritten.load(), seq_w);
}

TEST(ShmRing, ResyncReportsLostPerTypeAndTotal)
{
  Rig r(4);
  for (std::uint64_t i = 0; i < 4; ++i) {
    ASSERT_EQ(r.put(i, 0, 4), WriteResult::kWritten);
  }
  ASSERT_EQ(r.put(4, 0, 4), WriteResult::kFull);
  ASSERT_EQ(r.put(5, 0, 3), WriteResult::kFull);
  ASSERT_EQ(r.put(6, 0, 4), WriteResult::kFull);
  ASSERT_EQ(r.put(7, 0, 9), WriteResult::kFull);  // type >= 8: total only
  const RingCounters c = r.view.peek_counters();
  EXPECT_EQ(c.unwritten, 4u);
  EXPECT_EQ(c.unwritten_by_type[4], 2u);
  EXPECT_EQ(c.unwritten_by_type[3], 1u);
  std::uint64_t seq = 0;
  for (int i = 0; i < 4; ++i) {
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  }
  ASSERT_EQ(r.put(8, 0, 3), WriteResult::kWritten);
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.lost, 4u);
  EXPECT_EQ(g.lost_by_type[4], 2u);
  EXPECT_EQ(g.lost_by_type[3], 1u);
  EXPECT_EQ(g.lost_by_type[0], 0u);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(r.last_type, 3u);
}

TEST(ShmRing, ConsumerRestartGetsNewSessionAndStartsAtHead)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 5; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  // A new consumer process attaches (old one gone with 4 unread records).
  Consumer c2(r.mem.p, r.mem.bytes, ConsumerConfig{kTo});
  ASSERT_EQ(c2.attach(0x3333, 0), AttachResult::kOk);
  EXPECT_EQ(r.h().consumer_session.load(), 0x3333u);
  EXPECT_EQ(r.h().tail.load(), 5u);
  ASSERT_EQ(r.put(5), WriteResult::kWritten);
  EXPECT_TRUE(r.prod->attached());
  std::uint8_t b[128];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  ASSERT_EQ(c2.read(b, sizeof(b), t, len).status, ReadStatus::kRecord);
  EXPECT_EQ(payload_seq(b), 5u);  // the record after attach, not the old backlog
  EXPECT_EQ(c2.read(b, sizeof(b), t, len).status, ReadStatus::kEmpty);
  // The producer judges the new consumer, not the old one: still fills 8 more without a full.
  for (std::uint64_t i = 6; i < 14; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  EXPECT_EQ(r.put(14), WriteResult::kFull);
}

TEST(ShmRing, ProducerRestartMakesConsumerResyncAndNoStaleSlotIsDelivered)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 6; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  std::uint64_t seq = 0;
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  }
  const std::uint64_t old_cs = r.h().consumer_session.load();
  Producer p2(r.view, ProducerConfig{kTo});
  ASSERT_TRUE(p2.begin(0x9999, 0));
  EXPECT_EQ(r.h().head.load(), 0u);
  std::uint8_t b[kPayLen];
  make_payload(100, b);
  EXPECT_EQ(p2.write(0, b, kPayLen, 0), WriteResult::kNotAttached);  // detached until resync
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.cause, ResyncCause::kProducerRestart);
  EXPECT_NE(r.h().consumer_session.load(), old_cs);
  EXPECT_NE(r.h().consumer_session.load(), 0u);
  EXPECT_EQ(r.get(seq).status, ReadStatus::kEmpty);  // old slots 3..5 never delivered
  make_payload(101, b);
  ASSERT_EQ(p2.write(0, b, kPayLen, 0), WriteResult::kWritten);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 101u);
  EXPECT_EQ(detail::load_le64(r.view.slot(0) + kSlotOffSession), 0x9999u);
}

TEST(ShmRing, ProducerRestartWaitsForTheConsumerEvenWhenItsTailLooksValid)
{
  // The old consumer read nothing (tail 0), so its tail is also a valid tail for the new
  // session. The new producer must still wait for the resync; otherwise the record it writes
  // now would be skipped by that resync without being counted anywhere.
  Rig r(8);
  for (std::uint64_t i = 0; i < 3; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  Producer p2(r.view, ProducerConfig{kTo});
  ASSERT_TRUE(p2.begin(0x9999, 0));
  std::uint8_t b[kPayLen];
  make_payload(100, b);
  EXPECT_EQ(p2.write(0, b, kPayLen, 0), WriteResult::kNotAttached);
  EXPECT_EQ(r.h().head.load(), 0u);
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kResync);
  EXPECT_EQ(r.get(seq).status, ReadStatus::kEmpty);
  make_payload(101, b);
  ASSERT_EQ(p2.write(0, b, kPayLen, 0), WriteResult::kWritten);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 101u);
}

TEST(ShmRing, ConsumerTailFromAnOlderProducerSessionIsNotTakenAsFull)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 8; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  std::uint64_t seq = 0;
  for (int i = 0; i < 8; ++i) {
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  }
  Producer p2(r.view, ProducerConfig{kTo});
  ASSERT_TRUE(p2.begin(0x9999, 0));
  // Race: a consumer publishes a new session before moving its tail (still 8, head is 0).
  r.h().consumer_session.store(0x4444);
  std::uint8_t b[kPayLen] = {};
  EXPECT_EQ(p2.write(0, b, kPayLen, 0), WriteResult::kNotAttached);
  EXPECT_EQ(p2.fault(), RingFault::kNone);
  EXPECT_EQ(p2.free_slots(), 0u);
}

TEST(ShmRing, VersionOrSizeMismatchIsRefusedWithRingVersion)
{
  Mem m(RingView::bytes_for(96, 8));
  RingView v;
  ASSERT_EQ(v.init(m.p, m.bytes, 96, 8), RingView::Status::kOk);
  Producer p(v, ProducerConfig{kTo});
  ASSERT_TRUE(p.begin(1, 0));
  {
    Consumer c(m.p, m.bytes);
    v.header()->version.store(2);
    EXPECT_EQ(c.attach(5, 0), AttachResult::kVersion);
    EXPECT_EQ(c.fault(), RingFault::kVersion);
    EXPECT_FALSE(c.attached());
    v.header()->version.store(kRingVersion);
  }
  {
    Consumer c(m.p, m.bytes);
    v.header()->magic.store(0x1234);
    EXPECT_EQ(c.attach(5, 0), AttachResult::kVersion);
    v.header()->magic.store(kMagic);
  }
  {
    Consumer c(m.p, m.bytes - 1);  // mapping smaller than the geometry says
    EXPECT_EQ(c.attach(5, 0), AttachResult::kVersion);
  }
  {
    Consumer c(m.p, m.bytes);
    v.header()->capacity.store(6);
    EXPECT_EQ(c.attach(5, 0), AttachResult::kVersion);
    v.header()->capacity.store(8);
  }
  {
    Consumer c(m.p, m.bytes);
    v.header()->magic.store(0);  // not formatted yet: retry, not a fault
    EXPECT_EQ(c.attach(5, 0), AttachResult::kNotReady);
    EXPECT_EQ(c.fault(), RingFault::kNone);
    v.header()->magic.store(kMagic);
  }
  EXPECT_EQ(v.header()->consumer_session.load(), 0u);  // a refused attach writes nothing
  Consumer ok(m.p, m.bytes);
  EXPECT_EQ(ok.attach(5, 0), AttachResult::kOk);
}

TEST(ShmRing, ReformatUnderAnAttachedConsumerDetachesItWithRingVersion)
{
  Rig r(8, 96);
  std::uint64_t seq = 0;
  ASSERT_EQ(r.put(0), WriteResult::kWritten);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  RingView v2;
  ASSERT_EQ(v2.init(r.mem.p, r.mem.bytes, 64, 8), RingView::Status::kOk);  // new geometry
  Producer p2(v2, ProducerConfig{kTo});
  ASSERT_TRUE(p2.begin(0x7777, 0));
  EXPECT_EQ(r.get(seq).status, ReadStatus::kNotAttached);
  EXPECT_EQ(r.cons->fault(), RingFault::kVersion);
}

TEST(ShmRing, StaleConsumerLatchesFaultCountsAndResumesAfterReattach)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 3; ++i) {
    ASSERT_EQ(r.put(i, 0), WriteResult::kWritten);
  }
  EXPECT_EQ(r.put(3, kTo - 1), WriteResult::kWritten);  // just inside t_to
  EXPECT_EQ(r.put(4, kTo), WriteResult::kStaleConsumer);
  EXPECT_EQ(r.prod->fault(), RingFault::kStaleConsumer);
  EXPECT_EQ(r.h().fault.load(), 11u);
  EXPECT_EQ(r.h().stale_events.load(), 1u);
  EXPECT_EQ(r.put(5, kTo + 1), WriteResult::kStaleConsumer);
  EXPECT_EQ(r.h().unwritten.load(), 2u);
  EXPECT_EQ(r.h().stale_events.load(), 1u);
  // A new consumer attaches: the fault clears and writes resume (epoch raised).
  Consumer c2(r.mem.p, r.mem.bytes, ConsumerConfig{kTo});
  ASSERT_EQ(c2.attach(0x5555, kTo + 2), AttachResult::kOk);
  ASSERT_EQ(r.put(6, kTo + 3), WriteResult::kWritten);
  EXPECT_EQ(r.prod->fault(), RingFault::kNone);
  EXPECT_EQ(r.h().fault.load(), 0u);
  EXPECT_EQ(r.h().epoch.load(), 1u);
  std::uint8_t b[128];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  const ReadResult g = c2.read(b, sizeof(b), t, len);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.lost, 0u);  // nothing was refused after this consumer attached
  ASSERT_EQ(c2.read(b, sizeof(b), t, len).status, ReadStatus::kRecord);
  EXPECT_EQ(payload_seq(b), 6u);
  // Its heartbeat keeps it alive past t_to.
  c2.heartbeat(kTo + 400 * kMs);
  EXPECT_EQ(r.put(7, kTo + 800 * kMs), WriteResult::kWritten);
}

TEST(ShmRing, StaleConsumerWithAnEmptyRingStaysFaultedUntilItIsAlive)
{
  Rig r(8);
  ASSERT_EQ(r.put(0, 0), WriteResult::kWritten);
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);  // drained, then the consumer goes quiet
  EXPECT_EQ(r.put(1, kTo), WriteResult::kStaleConsumer);
  EXPECT_EQ(r.put(2, kTo + 1), WriteResult::kStaleConsumer);  // drained but dead: no resume
  EXPECT_EQ(r.put(3, 3 * kTo), WriteResult::kStaleConsumer);
  EXPECT_EQ(r.h().epoch.load(), 0u);
  r.cons->heartbeat(3 * kTo + 1);
  ASSERT_EQ(r.put(4, 3 * kTo + 2), WriteResult::kWritten);
  EXPECT_EQ(r.h().epoch.load(), 1u);
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.lost, 3u);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 4u);
}

TEST(ShmRing, AnEpochBoundaryAheadOfTheTailCountsTheSkippedRecords)
{
  // Defence in depth: a header whose resume_index is ahead of the consumer's tail (this producer
  // never writes one) must not make records disappear silently.
  Rig r(8);
  ASSERT_EQ(r.put(0), WriteResult::kWritten);
  ASSERT_EQ(r.put(1), WriteResult::kWritten);
  r.h().resume_index.store(2);
  r.h().epoch.store(5);
  std::uint64_t seq = 0;
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.lost, 2u);
  EXPECT_EQ(r.cons->tail(), 2u);
  EXPECT_EQ(r.h().tail.load(), 2u);
  EXPECT_EQ(r.get(seq).status, ReadStatus::kEmpty);
}

TEST(ShmRing, PausedConsumerWithSameSessionReadsItsBacklogThenSeesTheExactGap)
{
  Rig r(8);
  for (std::uint64_t i = 0; i < 3; ++i) {
    ASSERT_EQ(r.put(i, 0), WriteResult::kWritten);
  }
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  for (std::uint64_t i = 3; i < 8; ++i) {  // stale from t_to on: 5 refused
    EXPECT_EQ(r.put(i, kTo + static_cast<std::int64_t>(i)), WriteResult::kStaleConsumer);
  }
  r.cons->heartbeat(kTo + 100);  // the same consumer wakes up
  EXPECT_EQ(r.put(8, kTo + 200), WriteResult::kStaleConsumer);  // alive, but not drained yet
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 1u);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 2u);
  EXPECT_EQ(r.get(seq).status, ReadStatus::kEmpty);
  ASSERT_EQ(r.put(9, kTo + 300), WriteResult::kWritten);
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.lost, 6u);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 9u);
  EXPECT_EQ(seq, 3u + g.lost);
}

TEST(ShmRing, StaleProducerIsDetectedOnTheConsumersClock)
{
  Rig r(8);
  EXPECT_FALSE(r.cons->producer_stale(100 * kMs));
  r.prod->heartbeat(300 * kMs);
  EXPECT_FALSE(r.cons->producer_stale(400 * kMs));
  EXPECT_FALSE(r.cons->producer_stale(400 * kMs + kTo - 1));
  EXPECT_TRUE(r.cons->producer_stale(400 * kMs + kTo));
  EXPECT_EQ(r.cons->fault(), RingFault::kStaleProducer);
  r.prod->heartbeat(1000 * kMs);
  EXPECT_FALSE(r.cons->producer_stale(1001 * kMs));
  EXPECT_EQ(r.cons->fault(), RingFault::kNone);
}

TEST(ShmRing, MonotonicTimeGoingBackwardsDoesNotTripAStaleCheck)
{
  const std::int64_t s = 1'000'000'000;
  Mem m(RingView::bytes_for(96, 8));
  RingView v;
  ASSERT_EQ(v.init(m.p, m.bytes, 96, 8), RingView::Status::kOk);
  Producer p(v, ProducerConfig{kTo});
  Consumer c(m.p, m.bytes, ConsumerConfig{kTo});
  ASSERT_TRUE(p.begin(1, 10 * s));
  ASSERT_EQ(c.attach(2, 10 * s), AttachResult::kOk);
  std::uint8_t b[kPayLen] = {};
  ASSERT_EQ(p.write(0, b, kPayLen, 10 * s), WriteResult::kWritten);  // attached at 10 s
  // Producer: the clock jumps back to 2 s, the consumer heartbeat changes then, and the clock
  // comes back to 10.3 s. Only 0.3 s have passed since the last anchor: not stale.
  c.heartbeat(2 * s);
  EXPECT_EQ(p.write(0, b, kPayLen, 2 * s), WriteResult::kWritten);
  EXPECT_EQ(p.write(0, b, kPayLen, 10 * s + 300 * kMs), WriteResult::kWritten);
  EXPECT_EQ(p.fault(), RingFault::kNone);
  EXPECT_EQ(p.clock_backwards(), 1u);
  // Consumer: same pattern for the producer heartbeat.
  p.heartbeat(2 * s);
  EXPECT_FALSE(c.producer_stale(2 * s));
  EXPECT_FALSE(c.producer_stale(10 * s + 300 * kMs));
  EXPECT_GE(c.clock_backwards(), 1u);
}

TEST(ShmRing, CleanConsumerDetachIsNotAttachedAndNotAFault)
{
  Rig r(8);
  ASSERT_EQ(r.put(0), WriteResult::kWritten);
  r.cons->detach();
  EXPECT_EQ(r.h().consumer_session.load(), 0u);
  EXPECT_EQ(r.put(1, 10 * kTo), WriteResult::kNotAttached);
  EXPECT_EQ(r.prod->fault(), RingFault::kNone);
  EXPECT_EQ(r.h().unwritten.load(), 0u);
  EXPECT_EQ(r.h().not_attached.load(), 1u);
  ASSERT_EQ(r.cons->attach(0x6666, 10 * kTo), AttachResult::kOk);
  EXPECT_EQ(r.put(2, 10 * kTo), WriteResult::kWritten);
}

TEST(ShmRing, TooLongIsRefusedAndNoRoomConsumesNothing)
{
  Rig r(8, 96);  // max payload 72
  std::uint8_t b[80] = {};
  EXPECT_EQ(r.prod->write(0, b, 73, 0), WriteResult::kTooLong);
  EXPECT_EQ(r.prod->too_long(), 1u);
  EXPECT_EQ(r.h().head.load(), 0u);
  ASSERT_EQ(r.prod->write(0, b, 72, 0), WriteResult::kWritten);
  std::uint8_t out[16];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  EXPECT_EQ(r.cons->read(out, sizeof(out), t, len).status, ReadStatus::kNoRoom);
  EXPECT_EQ(len, 72u);
  EXPECT_EQ(r.cons->tail(), 0u);
  std::uint8_t big[128];
  EXPECT_EQ(r.cons->read(big, sizeof(big), t, len).status, ReadStatus::kRecord);
}

TEST(ShmRing, SkipDropsARecordTooLongForTheBufferAndTheNextIsDelivered)
{
  Rig r(8, 96);  // max payload 72
  std::uint8_t big[72] = {};
  ASSERT_EQ(r.prod->write(9, big, 72, 0), WriteResult::kWritten);
  ASSERT_EQ(r.put(7), WriteResult::kWritten);
  std::uint8_t out[16];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  ASSERT_EQ(r.cons->read(out, sizeof(out), t, len).status, ReadStatus::kNoRoom);
  ASSERT_EQ(r.cons->skip(t, len).status, ReadStatus::kRecord);
  EXPECT_EQ(t, 9u);
  EXPECT_EQ(len, 72u);
  EXPECT_EQ(r.cons->skipped(), 1u);
  EXPECT_EQ(r.cons->records(), 0u);
  EXPECT_EQ(r.h().tail.load(), 1u);  // published: the producer sees the slot freed
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 7u);
  EXPECT_EQ(r.cons->records(), 1u);
  EXPECT_EQ(r.cons->skip(t, len).status, ReadStatus::kEmpty);
  EXPECT_EQ(r.cons->skipped(), 1u);
}

TEST(ShmRing, SkipAcrossAProducerRestartIsAResyncAndDropsNothingNew)
{
  Rig r(8);
  ASSERT_EQ(r.put(1), WriteResult::kWritten);
  Producer p2(r.view, ProducerConfig{kTo});
  ASSERT_TRUE(p2.begin(0x9999, 0));
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  const ReadResult g = r.cons->skip(t, len);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.cause, ResyncCause::kProducerRestart);
  EXPECT_EQ(r.cons->skipped(), 0u);
  std::uint8_t b[kPayLen];
  make_payload(101, b);
  ASSERT_EQ(p2.write(0, b, kPayLen, 0), WriteResult::kWritten);
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 101u);
}

TEST(ShmRing, ReadNewestLeavesTheLastRecord)
{
  Rig r(16);
  for (std::uint64_t i = 0; i < 5; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
  }
  std::uint8_t b[128];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  std::uint64_t skipped = 0;
  ASSERT_EQ(r.cons->read_newest(b, sizeof(b), t, len, &skipped).status, ReadStatus::kRecord);
  EXPECT_EQ(payload_seq(b), 4u);
  EXPECT_EQ(skipped, 4u);
  EXPECT_EQ(r.cons->read_newest(b, sizeof(b), t, len).status, ReadStatus::kEmpty);
}

TEST(ShmRing, SlotWhoseHeaderDoesNotMatchIsNeverDelivered)
{
  Rig r(8);
  ASSERT_EQ(r.put(0), WriteResult::kWritten);
  ASSERT_EQ(r.put(1), WriteResult::kWritten);
  detail::store_le64(r.view.slot(0) + kSlotOffIndex, 12345);  // corrupt
  std::uint64_t seq = 77;
  const ReadResult g = r.get(seq);
  ASSERT_EQ(g.status, ReadStatus::kResync);
  EXPECT_EQ(g.cause, ResyncCause::kSlotMismatch);
  EXPECT_EQ(seq, 77u);
  EXPECT_EQ(r.get(seq).status, ReadStatus::kEmpty);  // jumped to head
  ASSERT_EQ(r.put(2), WriteResult::kWritten);
  detail::store_le64(r.view.slot(2) + kSlotOffSession, 1);  // a slot of another session
  EXPECT_EQ(r.get(seq).status, ReadStatus::kResync);
  ASSERT_EQ(r.put(3), WriteResult::kWritten);
  detail::store_le32(r.view.slot(3) + kSlotOffEpoch, 9);  // a slot of another epoch
  const ReadResult g3 = r.get(seq);
  ASSERT_EQ(g3.status, ReadStatus::kResync);
  EXPECT_EQ(g3.cause, ResyncCause::kSlotMismatch);
}

TEST(ShmRing, PeekCountersNeitherAttachesNorWrites)
{
  Mem m(RingView::bytes_for(96, 8));
  RingView v;
  ASSERT_EQ(v.init(m.p, m.bytes, 96, 8), RingView::Status::kOk);
  Producer p(v, ProducerConfig{kTo});
  ASSERT_TRUE(p.begin(1, 0));
  std::uint8_t b[kPayLen] = {};
  ASSERT_EQ(p.write(0, b, kPayLen, 0), WriteResult::kNotAttached);
  static std::uint8_t before[kHeaderBytes];
  std::memcpy(before, m.p, kHeaderBytes);
  RingView diag;
  ASSERT_EQ(diag.open(m.p, m.bytes), RingView::Status::kOk);
  const RingCounters c = diag.peek_counters();
  EXPECT_EQ(std::memcmp(before, m.p, kHeaderBytes), 0);  // not one byte written
  EXPECT_EQ(c.not_attached, 1u);
  EXPECT_EQ(c.producer_session, 1u);
  EXPECT_EQ(c.consumer_session, 0u);
  EXPECT_EQ(p.write(0, b, kPayLen, 0), WriteResult::kNotAttached);  // still nobody attached
  EXPECT_EQ(diag.peek_counters().not_attached, 2u);
}

TEST(ShmRing, NoAllocationInSteadyState)
{
  Rig r(16);
  std::uint8_t b[kPayLen];
  std::uint8_t out[128];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  std::uint64_t bad = 0;
  const std::uint64_t before = g_allocs.load();
  for (int i = 0; i < 10000; ++i) {
    const std::int64_t now = static_cast<std::int64_t>(i) * kMs;
    make_payload(static_cast<std::uint64_t>(i), b);
    const int burst = (i % 50 == 0) ? 20 : 1;  // some fulls, resumes and resyncs too
    for (int k = 0; k < burst; ++k) {
      r.prod->write(static_cast<std::uint16_t>(i & 7), b, kPayLen, now);
    }
    r.prod->heartbeat(now);
    r.cons->heartbeat(now);
    bad += r.cons->producer_stale(now) ? 1u : 0u;
    while (r.cons->read(out, sizeof(out), t, len).status != ReadStatus::kEmpty) {
    }
    r.cons->read_newest(out, sizeof(out), t, len);
    bad += r.view.peek_counters().head == 0 ? 1u : 0u;
  }
  const std::uint64_t after = g_allocs.load();
  EXPECT_EQ(after - before, 0u);
  EXPECT_EQ(bad, 0u);
  EXPECT_GT(r.h().full_events.load(), 0u);
}

// ------------------------------------------------------------------------------------------
// Concurrent producer and consumer. TwoThreads* are the TSan targets (one process, so TSan sees
// both sides); ForkTwoProcesses* use a real shm_open region in two processes.
// ------------------------------------------------------------------------------------------
constexpr std::uint16_t kEndType = 7;

// Producer loop shared by thread and fork tests. wait_for_space = true: a waiting producer (all N
// delivered); false: never waits, option 1 drops counted. Returns 0 on success.
int run_producer(const RingView & v, std::uint64_t n, bool wait_for_space)
{
  Producer p(v, ProducerConfig{std::int64_t{1} << 62});
  if (!p.begin(0xABCDEF, 0)) {
    return 10;
  }
  std::uint8_t b[kPayLen];
  make_payload(0, b);
  while (p.write(0, b, kPayLen, 0) == WriteResult::kNotAttached) {
    std::this_thread::yield();
  }
  for (std::uint64_t i = 1; i < n; ++i) {
    make_payload(i, b);
    if (wait_for_space) {
      while (p.free_slots() == 0) {
      }
      if (p.write(0, b, kPayLen, 0) != WriteResult::kWritten) {
        return 11;
      }
    } else {
      const WriteResult w = p.write(0, b, kPayLen, 0);
      if (w != WriteResult::kWritten && w != WriteResult::kFull) {
        return 12;
      }
    }
  }
  make_payload(n, b);
  while (p.write(kEndType, b, kPayLen, 0) != WriteResult::kWritten) {
  }
  return 0;
}

struct ConsumerOutcome
{
  std::uint64_t delivered = 0;
  std::uint64_t lost = 0;
  std::uint64_t bad = 0;  // order, checksum or accounting violations
  bool finished = false;
};

ConsumerOutcome run_consumer(void * mem, std::size_t bytes, std::uint64_t n, bool slow)
{
  ConsumerOutcome o;
  Consumer c(mem, bytes, ConsumerConfig{std::int64_t{1} << 62});
  const auto attach_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (c.attach(0x1234, 0) != AttachResult::kOk) {
    if (std::chrono::steady_clock::now() > attach_deadline) {
      return o;
    }
    std::this_thread::yield();
  }
  std::uint8_t out[128];
  std::uint16_t t = 0;
  std::uint16_t len = 0;
  std::uint64_t expect = 0;
  std::uint64_t pending = 0;
  std::uint64_t spin = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    const ReadResult r = c.read(out, sizeof(out), t, len);
    if (r.status == ReadStatus::kRecord) {
      if (!payload_ok(out, len)) {
        ++o.bad;
      }
      const std::uint64_t s = payload_seq(out);
      if (t == kEndType) {
        o.finished = true;
        break;
      }
      if (s != expect + pending) {
        ++o.bad;
      }
      expect = s + 1;
      pending = 0;
      ++o.delivered;
      if (slow && (s % 4096) < 2) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));  // let the ring fill
      }
    } else if (r.status == ReadStatus::kResync) {
      if (r.cause != ResyncCause::kEpochGap || r.lost_by_type[0] + r.lost_by_type[kEndType] !=
        r.lost)
      {
        ++o.bad;
      }
      pending += r.lost_by_type[0];
      o.lost += r.lost_by_type[0];
    } else if (++spin % 64 == 0) {
      std::this_thread::yield();
    }
  }
  if (o.delivered + o.lost != n) {
    ++o.bad;
  }
  return o;
}

TEST(ShmRingConcurrent, TwoThreadsDeliverOneMillionRecordsInOrderUntorn)
{
  constexpr std::uint64_t kN = 1'000'000;
  Mem m(RingView::bytes_for(96, 256));
  RingView v;
  ASSERT_EQ(v.init(m.p, m.bytes, 96, 256), RingView::Status::kOk);
  int prod_rc = -1;
  std::thread th([&] {prod_rc = run_producer(v, kN, true);});
  const ConsumerOutcome o = run_consumer(m.p, m.bytes, kN, false);
  th.join();
  EXPECT_EQ(prod_rc, 0);
  EXPECT_TRUE(o.finished);
  EXPECT_EQ(o.delivered, kN);
  EXPECT_EQ(o.lost, 0u);
  EXPECT_EQ(o.bad, 0u);
}

TEST(ShmRingConcurrent, TwoThreadsWithFullRingAccountForEveryRecord)
{
  constexpr std::uint64_t kN = 300'000;
  Mem m(RingView::bytes_for(96, 64));
  RingView v;
  ASSERT_EQ(v.init(m.p, m.bytes, 96, 64), RingView::Status::kOk);
  int prod_rc = -1;
  std::thread th([&] {prod_rc = run_producer(v, kN, false);});
  const ConsumerOutcome o = run_consumer(m.p, m.bytes, kN, true);
  th.join();
  EXPECT_EQ(prod_rc, 0);
  EXPECT_TRUE(o.finished);
  EXPECT_GT(o.lost, 0u);  // the ring did fill
  EXPECT_EQ(o.delivered + o.lost, kN);
  EXPECT_EQ(o.bad, 0u);
  EXPECT_EQ(v.peek_counters().unwritten_by_type[0], o.lost);
}

// Fork: parent creates the name and is the consumer; the child opens the name on its own
// (shm_open + mmap) and is the producer.
void fork_test(std::uint64_t n, std::uint32_t cap, bool wait_for_space, bool slow)
{
  char name[64];
  static int counter = 0;
  std::snprintf(name, sizeof(name), "/spine.test.ring.%d.%d", static_cast<int>(::getpid()),
    ++counter);
  const std::size_t bytes = RingView::bytes_for(96, cap);
  ShmRegion parent;
  ASSERT_TRUE(parent.create_or_open(name, bytes)) << parent.error();
  RingView pv;
  ASSERT_EQ(pv.init(parent.data(), parent.size(), 96, cap), RingView::Status::kOk);
  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    ShmRegion child;
    if (!child.create_or_open(name, bytes)) {
      ::_exit(20);
    }
    RingView cv;
    bool reused = false;
    if (cv.init(child.data(), child.size(), 96, cap, &reused) != RingView::Status::kOk ||
      !reused)
    {
      ::_exit(21);
    }
    ::_exit(run_producer(cv, n, wait_for_space));
  }
  ShmRegion reader;
  ASSERT_TRUE(reader.open_existing(name));
  const ConsumerOutcome o = run_consumer(reader.data(), reader.size(), n, slow);
  if (!o.finished) {
    ::kill(pid, SIGKILL);
  }
  int status = 0;
  ASSERT_EQ(::waitpid(pid, &status, 0), pid);
  EXPECT_TRUE(ShmRegion::unlink(name));
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_TRUE(o.finished);
  EXPECT_EQ(o.bad, 0u);
  EXPECT_EQ(o.delivered + o.lost, n);
  if (wait_for_space) {
    EXPECT_EQ(o.delivered, n);
  } else {
    EXPECT_GT(o.lost, 0u);
  }
}

TEST(ShmRingConcurrent, ForkTwoProcessesDeliverOneMillionRecordsInOrderOverShmOpen)
{
  fork_test(1'000'000, 256, true, false);
}

TEST(ShmRingConcurrent, ForkTwoProcessesWithFullRingAccountForEveryRecord)
{
  fork_test(300'000, 64, false, true);
}

TEST(ShmRegionTest, CreateOpenUnlink)
{
  char name[64];
  std::snprintf(name, sizeof(name), "/spine.test.region.%d", static_cast<int>(::getpid()));
  ShmRegion::unlink(name);
  ShmRegion c;
  EXPECT_FALSE(c.open_existing(name));
  EXPECT_EQ(c.error(), ENOENT);
  ShmRegion p;
  ASSERT_TRUE(p.create_or_open(name, RingView::bytes_for(64, 8)));
  EXPECT_EQ(p.size(), RingView::bytes_for(64, 8));
  ASSERT_TRUE(c.open_existing(name));
  EXPECT_EQ(c.size(), p.size());
  static_cast<std::uint8_t *>(p.data())[100] = 42;
  EXPECT_EQ(static_cast<std::uint8_t *>(c.data())[100], 42);  // same object
  ShmRegion moved(std::move(c));
  EXPECT_FALSE(c.is_open());
  EXPECT_TRUE(moved.is_open());
  EXPECT_TRUE(ShmRegion::unlink(name));
  ShmRegion after;
  EXPECT_FALSE(after.open_existing(name));
}

}  // namespace

// ------------------------------------------------------------------------------------------
// Hardware check 2026-12-14: both ends restarted on the same shm object with the SAME session ids
// (a fixed seed), and no ring re-synced. The ring now never republishes the id already in the
// header, so a restart is always visible. Both orders of the restart are covered.
// ------------------------------------------------------------------------------------------
namespace
{
// Delivers records after both sides restart with identical ids; consumer_first picks the order.
void restart_with_same_ids(bool consumer_first)
{
  Rig r;
  for (std::uint64_t i = 0; i < 5; ++i) {
    ASSERT_EQ(r.put(i), WriteResult::kWritten);
    std::uint64_t seq = 0;
    ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  }
  ASSERT_EQ(r.put(5), WriteResult::kWritten);  // left unread by the "dead" consumer
  delete r.prod;
  delete r.cons;
  r.prod = new Producer(r.view, ProducerConfig{kTo});
  r.cons = new Consumer(r.mem.p, r.mem.bytes, ConsumerConfig{kTo});
  if (consumer_first) {
    ASSERT_EQ(r.cons->attach(0x2222, 10 * kMs), AttachResult::kOk);  // same id as before
    ASSERT_TRUE(r.prod->begin(0x1111, 10 * kMs));                     // same id as before
  } else {
    ASSERT_TRUE(r.prod->begin(0x1111, 10 * kMs));
    ASSERT_EQ(r.cons->attach(0x2222, 10 * kMs), AttachResult::kOk);
  }
  EXPECT_NE(r.h().producer_session.load(), 0x1111u) << "a reused producer id must be replaced";
  // Within a few write/read rounds the two must find each other and deliver in order.
  std::uint64_t delivered = 0;
  std::uint64_t next = 100;
  for (int round = 0; round < 8 && delivered < 3; ++round) {
    r.put(next, (20 + round) * kMs);
    for (int k = 0; k < 4; ++k) {
      std::uint64_t seq = 0;
      const auto st = r.get(seq).status;
      if (st == ReadStatus::kRecord) {
        EXPECT_GE(seq, 100u) << "a record of the dead producer was delivered";
        ++delivered;
      } else if (st != ReadStatus::kResync) {
        break;
      }
    }
    ++next;
  }
  EXPECT_GE(delivered, 3u) << "the restarted pair never re-synced";
}
}  // namespace

TEST(ShmRing, RestartOfBothSidesWithSameIdsConsumerFirstStillDelivers)
{
  restart_with_same_ids(true);
}

TEST(ShmRing, RestartOfBothSidesWithSameIdsProducerFirstStillDelivers)
{
  restart_with_same_ids(false);
}

TEST(ShmRing, ProducerRestartWithSameIdIsAResyncForALiveConsumer)
{
  Rig r;
  ASSERT_EQ(r.put(1), WriteResult::kWritten);
  std::uint64_t seq = 0;
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  delete r.prod;
  r.prod = new Producer(r.view, ProducerConfig{kTo});
  ASSERT_TRUE(r.prod->begin(0x1111, 10 * kMs));  // the id it had before
  EXPECT_EQ(r.get(seq).status, ReadStatus::kResync);
  ASSERT_EQ(r.put(2, 20 * kMs), WriteResult::kWritten);
  ASSERT_EQ(r.get(seq).status, ReadStatus::kRecord);
  EXPECT_EQ(seq, 2u);
}
