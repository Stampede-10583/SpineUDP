// One side of one shared-memory ring, with its open/retry and heartbeat bookkeeping, for the
// companion and the synthetic stand-in for TavSLAM. ROS-free. Each port belongs to ONE thread (the
// ring's single producer or single consumer); no locks. Time is an injected CLOCK_MONOTONIC now_ns,
// used only for liveness (heartbeats, retries), never as data (D3).
//
//   ProducerPort: creates/reopens the POSIX shm name, formats it (or keeps a compatible header),
//                 begins a new producer session, writes records, raises producer_hb every hb period.
//   ConsumerPort: opens an existing name (retrying while it is absent), attaches, raises
//                 consumer_hb, reopens when the producer is stale or the ring was reformatted, and
//                 reads. Every kResync (and every reopen) is reported to the caller as a gap.
//
// The producer never unlinks its name on exit: a consumer still mapped keeps working until it sees
// the stale heartbeat and reopens, and the next producer start reuses the object.
#pragma once

#include <cstddef>
#include <cstdint>

#include "spine_link/shm_ring.hpp"

namespace spine::shm
{

class ProducerPort
{
public:
  ProducerPort(const char * name, std::uint32_t payload_bytes, std::uint32_t capacity,
    std::int64_t t_to_ns, std::int64_t hb_period_ns)
  : name_(name), slot_size_(slot_size_for(payload_bytes)), capacity_(capacity),
    t_to_ns_(t_to_ns), hb_period_ns_(hb_period_ns), producer_(view_, ProducerConfig{t_to_ns}) {}

  static constexpr std::uint32_t slot_size_for(std::uint32_t payload)
  {
    return static_cast<std::uint32_t>((kSlotHeaderBytes + payload + 7u) & ~std::size_t{7});
  }

  // Setup (not hot): open, format or reuse, begin a session. False on any failure (errno kept).
  bool open(std::uint64_t session, std::int64_t now_ns)
  {
    const std::size_t bytes = RingView::bytes_for(slot_size_, capacity_);
    if (!region_.create_or_open(name_, bytes)) {
      return false;
    }
    if (view_.init(region_.data(), region_.size(), slot_size_, capacity_) != RingView::Status::kOk) {
      region_.close();
      return false;
    }
    producer_ = Producer(view_, ProducerConfig{t_to_ns_});
    if (!producer_.begin(session, now_ns)) {
      return false;
    }
    next_hb_ns_ = now_ns + hb_period_ns_;
    open_ = true;
    return true;
  }

  bool is_open() const {return open_;}

  WriteResult write(std::uint16_t type, const std::uint8_t * p, std::uint16_t len,
    std::int64_t now_ns)
  {
    if (!open_) {
      return WriteResult::kNotBegun;
    }
    tick(now_ns);
    return producer_.write(type, p, len, now_ns);
  }

  // Call often (at least every hb period); raises producer_hb on its grid.
  void tick(std::int64_t now_ns)
  {
    if (!open_) {
      return;
    }
    if (now_ns >= next_hb_ns_ || now_ns < next_hb_ns_ - 2 * hb_period_ns_) {
      producer_.heartbeat(now_ns);
      next_hb_ns_ = now_ns + hb_period_ns_;
    }
  }

  RingFault fault() const {return open_ ? producer_.fault() : RingFault::kNone;}
  RingCounters counters() const {return open_ ? view_.peek_counters() : RingCounters{};}
  // The producer session id actually published. open() may publish a different id than the one
  // passed (detail::distinct_session never republishes the id already in the header). 0 if not open.
  std::uint64_t session() const {return open_ ? producer_.session() : 0;}

private:
  const char * name_;
  std::uint32_t slot_size_;
  std::uint32_t capacity_;
  std::int64_t t_to_ns_;
  std::int64_t hb_period_ns_;
  ShmRegion region_;
  RingView view_;
  Producer producer_;
  std::int64_t next_hb_ns_ = 0;
  bool open_ = false;
};

class ConsumerPort
{
public:
  ConsumerPort(const char * name, std::int64_t t_to_ns, std::int64_t hb_period_ns,
    std::uint64_t seed)
  : name_(name), hb_period_ns_(hb_period_ns), rng_(seed | 1u),
    consumer_(nullptr, 0, ConsumerConfig{t_to_ns}) {}

  // Opens/attaches if needed, heartbeats, reopens on a stale producer. Returns true if attached.
  // A reopen after having been attached sets `gap` (data may have been lost).
  bool service(std::int64_t now_ns, bool & gap)
  {
    gap = false;
    if (consumer_.attached()) {
      const bool reformatted = !consumer_.view().identity_matches();
      if (reformatted || consumer_.producer_stale(now_ns)) {
        // Remember the dead producer's header, so that reattaching to the very same dead
        // producer (it never unlinks its name) neither clears RING_STALE_PRODUCER nor counts
        // another gap every T_to (review 2026-12-13).
        const RingCounters c = consumer_.view().peek_counters();
        const bool same_dead = stale_ && c.producer_session == at_stale_.producer_session &&
          c.producer_hb == at_stale_.producer_hb && c.head == at_stale_.head;
        if (!reformatted) {
          stale_ = true;
          at_stale_ = c;
        }
        consumer_.detach();
        region_.close();
        if (!same_dead) {
          gap = true;
          ++reopens_;
        }
        next_try_ns_ = now_ns;
      } else {
        if (stale_) {
          const RingCounters c = consumer_.view().peek_counters();
          if (c.producer_session != at_stale_.producer_session ||
            c.producer_hb != at_stale_.producer_hb || c.head != at_stale_.head)
          {
            stale_ = false;  // the producer is alive again
          }
        }
        if (now_ns >= next_hb_ns_ || now_ns < next_hb_ns_ - 2 * hb_period_ns_) {
          consumer_.heartbeat(now_ns);
          next_hb_ns_ = now_ns + hb_period_ns_;
        }
        return true;
      }
    }
    if (now_ns < next_try_ns_) {
      return false;
    }
    next_try_ns_ = now_ns + hb_period_ns_;
    if (!region_.is_open() && !region_.open_existing(name_)) {
      return false;
    }
    consumer_.rebind(region_.data(), region_.size());
    const AttachResult a = consumer_.attach(next_session(), now_ns);
    if (a == AttachResult::kVersion) {
      version_fault_ = true;
      region_.close();
      return false;
    }
    if (a != AttachResult::kOk) {
      region_.close();
      return false;
    }
    version_fault_ = false;
    consumer_.heartbeat(now_ns);
    next_hb_ns_ = now_ns + hb_period_ns_;
    // No gap here: a reattach follows a detach that already reported it (or the first attach).
    ever_attached_ = true;
    return true;
  }

  Consumer & consumer() {return consumer_;}
  RingFault fault() const
  {
    if (version_fault_) {
      return RingFault::kVersion;
    }
    if (stale_) {
      return RingFault::kStaleProducer;  // latched until the producer shows life again
    }
    return consumer_.attached() ? consumer_.fault() : RingFault::kNone;
  }
  std::uint64_t reopens() const {return reopens_;}

private:
  std::uint64_t next_session()
  {
    // splitmix64; never 0
    std::uint64_t z = (rng_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    z ^= z >> 31;
    return z != 0 ? z : 1;
  }

  const char * name_;
  std::int64_t hb_period_ns_;
  std::uint64_t rng_;
  ShmRegion region_;
  Consumer consumer_;
  std::int64_t next_try_ns_ = 0;
  std::int64_t next_hb_ns_ = 0;
  std::uint64_t reopens_ = 0;
  bool ever_attached_ = false;
  bool version_fault_ = false;
  bool stale_ = false;
  RingCounters at_stale_{};
};

}  // namespace spine::shm
