// ProducerPort / ConsumerPort (ring_ports.hpp): open and retry, heartbeats on their grid, a gap on
// a producer restart and on a stale producer, and delivery in between. Real POSIX shm, unique names.
#include <gtest/gtest.h>

#include <unistd.h>

#include <array>
#include <cstdint>
#include <string>

#include "spine_link/ring_ports.hpp"

using spine::shm::ConsumerPort;
using spine::shm::ProducerPort;
using spine::shm::ReadStatus;
using spine::shm::WriteResult;

namespace
{
constexpr std::int64_t kMs = 1'000'000;

std::string unique_name(const char * tag)
{
  return "/spine_test_ports_" + std::to_string(::getpid()) + "_" + tag;
}

struct Unlink
{
  std::string name;
  ~Unlink() {spine::shm::ShmRegion::unlink(name.c_str());}
};

ReadStatus read_one(ConsumerPort & c, std::uint8_t & value)
{
  std::array<std::uint8_t, 64> buf{};
  std::uint16_t type = 0;
  std::uint16_t len = 0;
  const auto r = c.consumer().read(buf.data(), buf.size(), type, len);
  value = buf[0];
  return r.status;
}
}  // namespace

TEST(RingPorts, ConsumerRetriesUntilProducerExistsThenDelivers)
{
  const Unlink u{unique_name("retry")};
  ConsumerPort c(u.name.c_str(), 500 * kMs, 100 * kMs, 7);
  bool gap = false;
  EXPECT_FALSE(c.service(0, gap));          // no such name yet
  ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  ASSERT_TRUE(p.open(11, 0));
  EXPECT_FALSE(c.service(50 * kMs, gap));   // retry interval not reached
  EXPECT_TRUE(c.service(100 * kMs, gap));
  EXPECT_FALSE(gap);                        // first attach is not a gap
  const std::uint8_t rec[1] = {42};
  EXPECT_EQ(p.write(1, rec, 1, 110 * kMs), WriteResult::kWritten);
  std::uint8_t v = 0;
  EXPECT_EQ(read_one(c, v), ReadStatus::kRecord);
  EXPECT_EQ(v, 42);
}

TEST(RingPorts, StaleProducerMakesConsumerReopenWithAGap)
{
  const Unlink u{unique_name("stale")};
  ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  ASSERT_TRUE(p.open(11, 0));
  ConsumerPort c(u.name.c_str(), 500 * kMs, 100 * kMs, 7);
  bool gap = false;
  ASSERT_TRUE(c.service(0, gap));
  // Producer heartbeats keep the consumer attached.
  for (std::int64_t t = 100; t <= 1000; t += 100) {
    p.tick(t * kMs);
    ASSERT_TRUE(c.service(t * kMs, gap)) << t;
    EXPECT_FALSE(gap);
  }
  // Producer stops: after T_to the consumer detaches and reports a gap.
  bool saw_gap = false;
  for (std::int64_t t = 1100; t <= 2000; t += 100) {
    c.service(t * kMs, gap);
    saw_gap = saw_gap || gap;
  }
  EXPECT_TRUE(saw_gap);
  EXPECT_EQ(c.reopens(), 1u);  // reattaching to the same dead producer is not another gap
  EXPECT_EQ(c.fault(), spine::shm::RingFault::kStaleProducer);
  // Still dead much later: the fault stays latched and no further gap is counted.
  for (std::int64_t t = 2100; t <= 6000; t += 100) {
    c.service(t * kMs, gap);
    EXPECT_FALSE(gap) << t;
    EXPECT_EQ(c.fault(), spine::shm::RingFault::kStaleProducer) << t;
  }
  EXPECT_EQ(c.reopens(), 1u);
  // The producer heartbeats again: the fault clears.
  p.tick(6100 * kMs);
  c.service(6100 * kMs, gap);
  c.service(6200 * kMs, gap);
  EXPECT_EQ(c.fault(), spine::shm::RingFault::kNone);
}

TEST(RingPorts, ProducerRestartIsAResyncForTheConsumer)
{
  const Unlink u{unique_name("restart")};
  ConsumerPort c(u.name.c_str(), 500 * kMs, 100 * kMs, 7);
  bool gap = false;
  {
    ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
    ASSERT_TRUE(p.open(11, 0));
    ASSERT_TRUE(c.service(0, gap));
    const std::uint8_t rec[1] = {1};
    ASSERT_EQ(p.write(1, rec, 1, 10 * kMs), WriteResult::kWritten);
  }
  ProducerPort p2(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  ASSERT_TRUE(p2.open(22, 20 * kMs));        // same name, new producer session
  std::uint8_t v = 0;
  EXPECT_EQ(read_one(c, v), ReadStatus::kResync);
  const std::uint8_t rec[1] = {2};
  // The new producer counts the consumer attached only after its resync (new consumer_session).
  EXPECT_EQ(p2.write(1, rec, 1, 30 * kMs), WriteResult::kWritten);
  EXPECT_EQ(read_one(c, v), ReadStatus::kRecord);
  EXPECT_EQ(v, 2);
}

TEST(RingPorts, HeartbeatOnlyOnItsGrid)
{
  const Unlink u{unique_name("grid")};
  ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  ASSERT_TRUE(p.open(11, 0));
  const auto hb0 = p.counters().producer_hb;
  for (std::int64_t t = 1; t < 100; ++t) {
    p.tick(t * kMs);
  }
  EXPECT_EQ(p.counters().producer_hb, hb0);
  p.tick(100 * kMs);
  EXPECT_EQ(p.counters().producer_hb, hb0 + 1);
}

TEST(RingPorts, SlotSizeRoundsToEight)
{
  EXPECT_EQ(ProducerPort::slot_size_for(360), 384u);
  EXPECT_EQ(ProducerPort::slot_size_for(88), 112u);
  EXPECT_EQ(ProducerPort::slot_size_for(96), 120u);
  EXPECT_EQ(ProducerPort::slot_size_for(48), 72u);
}

TEST(RingPorts, ProducerSessionIsTheIdActuallyPublished)
{
  const Unlink u{unique_name("sid")};
  ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  EXPECT_EQ(p.session(), 0u);                 // not open
  ASSERT_TRUE(p.open(11, 0));
  EXPECT_EQ(p.session(), 11u);
  EXPECT_EQ(p.session(), p.counters().producer_session);
  ProducerPort p2(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  ASSERT_TRUE(p2.open(11, 10 * kMs));         // same id asked for: never republished
  EXPECT_NE(p2.session(), 11u);
  EXPECT_NE(p2.session(), 0u);
  EXPECT_EQ(p2.session(), p2.counters().producer_session);
}

// Hardware check 2026-12-14, step 8: TavSLAM (producer here) died, the companion's consumer saw it
// stale, and the restarted TavSLAM came back with the SAME producer session id (a fixed seed).
// The consumer must re-sync and deliver again.
TEST(RingPorts, ProducerRestartWithSameIdAfterStaleIsDelivered)
{
  const Unlink u{unique_name("sameid")};
  ConsumerPort c(u.name.c_str(), 500 * kMs, 100 * kMs, 7);
  bool gap = false;
  {
    ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
    ASSERT_TRUE(p.open(0x5555, 0));
    ASSERT_TRUE(c.service(0, gap));
    const std::uint8_t rec[1] = {1};
    ASSERT_EQ(p.write(1, rec, 1, 10 * kMs), WriteResult::kWritten);
    std::uint8_t v = 0;
    ASSERT_EQ(read_one(c, v), ReadStatus::kRecord);
  }
  for (std::int64_t t = 100; t <= 2000; t += 100) {  // dead producer: stale, reattach loop
    c.service(t * kMs, gap);
  }
  ProducerPort p2(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
  ASSERT_TRUE(p2.open(0x5555, 2050 * kMs));  // the same id as the dead one
  bool delivered = false;
  for (std::int64_t t = 2100; t <= 4000 && !delivered; t += 100) {
    p2.tick(t * kMs);
    c.service(t * kMs, gap);
    const std::uint8_t rec[1] = {9};
    p2.write(1, rec, 1, t * kMs);
    for (int k = 0; k < 3; ++k) {
      std::uint8_t v = 0;
      const auto st = read_one(c, v);
      if (st == ReadStatus::kRecord && v == 9) {
        delivered = true;
        break;
      }
      if (st != ReadStatus::kResync) {
        break;
      }
    }
  }
  EXPECT_TRUE(delivered) << "a producer restarted with the same id was never re-synced";
  EXPECT_EQ(c.fault(), spine::shm::RingFault::kNone);
}

// Step 6: both the producer and the consumer restart with the ids they had before.
TEST(RingPorts, BothSidesRestartWithSameIdsIsDelivered)
{
  const Unlink u{unique_name("bothsame")};
  for (int run = 0; run < 3; ++run) {
    ProducerPort p(u.name.c_str(), 48, 8, 500 * kMs, 100 * kMs);
    ConsumerPort c(u.name.c_str(), 500 * kMs, 100 * kMs, 7);  // same seed every run
    const std::int64_t t0 = run * 10'000 * kMs;
    bool gap = false;
    // The consumer may come up first (it attaches to the previous run's header) or second.
    if (run % 2 == 0) {
      c.service(t0, gap);
      ASSERT_TRUE(p.open(0x7777, t0));
    } else {
      ASSERT_TRUE(p.open(0x7777, t0));
    }
    bool delivered = false;
    for (std::int64_t t = 100; t <= 3000 && !delivered; t += 100) {
      const std::int64_t now = t0 + t * kMs;
      p.tick(now);
      c.service(now, gap);
      const std::uint8_t rec[1] = {static_cast<std::uint8_t>(40 + run)};
      p.write(1, rec, 1, now);
      for (int k = 0; k < 3; ++k) {
        std::uint8_t v = 0;
        const auto st = read_one(c, v);
        if (st == ReadStatus::kRecord && v == 40 + run) {
          delivered = true;
          break;
        }
        if (st != ReadStatus::kResync) {
          break;
        }
      }
    }
    EXPECT_TRUE(delivered) << "run " << run << ": the restarted pair never re-synced";
  }
}
