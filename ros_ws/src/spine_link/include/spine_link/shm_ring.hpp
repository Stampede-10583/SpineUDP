// Single-producer, single-consumer ring over shared memory (docs/shm-ring.md, version 1).
// Header-only, ROS-free, no spine-specific assumptions: TavSLAM uses the same Producer for
// /tavslam.session and /tavslam.pose, and the companion uses it for /spine.data and /spine.session.
//
// Rules this file holds to:
//   - One writing thread per side. No locks, no allocation after open, no exceptions, no clock:
//     every time is an injected monotonic now_ns, used only for liveness (heartbeats).
//   - The header is a struct of lock-free std::atomic in shared memory (by design, the one place a
//     struct sits over a buffer). Slots are plain bytes with explicit little-endian fields.
//   - Full ring = option 1 of shm-ring.md section 5: the producer never waits and never overwrites.
//     It latches RING_FULL, counts every record it does not write (total and per type), and resumes
//     only once the consumer has drained the ring. Resuming raises `epoch`, and the consumer is shown
//     that boundary as kResync carrying the exact number of records lost: a record after a resume
//     is never delivered as if it followed the record before the full.
//   - A stale consumer (its heartbeat did not change for t_to on the producer's own clock) is
//     handled the same way: latch RING_STALE_CONSUMER, count, resume (with an epoch raise) once the
//     consumer is alive again and has drained, or a new consumer has attached.
//
// Torn-slot safety (which defence): release/acquire on head and tail. The producer writes a slot,
// then stores head with release; the consumer loads head with acquire, so every slot below head is
// complete when copied. The producer reuses a slot only after loading tail (acquire) past it, and
// the consumer stores tail (release) only after its copy. While the producer is detached (after a
// restart, or with a stale consumer) it writes no slot at all. The slot header (session, epoch,
// index) is checked as well, but only to reject slots of an older producer session or epoch and
// corruption; it is not what makes a copy untorn. Tests: TwoThreads* (run under TSan) and
// ForkTwoProcesses* (payload carries its index and a checksum).
//
// Deviation from shm-ring.md section 4, on purpose: begin() keeps `epoch` (it only rises), because
// resetting it would show a consumer still on the old session a false epoch change. The consumer
// tells producer sessions apart by producer_session.
#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <random>
#include <type_traits>

namespace spine::shm
{

// ------------------------------------------------------------------------------------------
// Constants
// ------------------------------------------------------------------------------------------
inline constexpr std::uint32_t kRingVersion = 1;
inline constexpr std::size_t kHeaderBytes = 4096;   // the header owns the whole first page
inline constexpr std::size_t kTypeBuckets = 8;      // per-type unwritten counters, types 0..7

// "SPINERNG" as the bytes of a little-endian u64 (the bytes read SPINERNG in /dev/shm on LE).
inline constexpr std::uint64_t kMagic =
  std::uint64_t{'S'} | (std::uint64_t{'P'} << 8) | (std::uint64_t{'I'} << 16) |
  (std::uint64_t{'N'} << 24) | (std::uint64_t{'E'} << 32) | (std::uint64_t{'R'} << 40) |
  (std::uint64_t{'N'} << 48) | (std::uint64_t{'G'} << 56);

// Slot header, little-endian, at the start of every slot. Payload follows.
inline constexpr std::size_t kSlotOffType = 0;      // u16
inline constexpr std::size_t kSlotOffLen = 2;       // u16
inline constexpr std::size_t kSlotOffEpoch = 4;     // u32
inline constexpr std::size_t kSlotOffSession = 8;   // u64 producer_session
inline constexpr std::size_t kSlotOffIndex = 16;    // u64 record index (= position, consecutive)
inline constexpr std::size_t kSlotHeaderBytes = 24;

// Record types, ring names and slot sizes live in ring_records.hpp; the ring treats `type` as
// opaque. Types 0..7 get their own unwritten counter; larger types are counted in the total only.

// Values equal spine::session::Fault codes (session-handshake build spec).
enum class RingFault : std::uint32_t
{
  kNone = 0,
  kFull = 10,
  kStaleConsumer = 11,
  kVersion = 12,
  kStaleProducer = 13,
};

// ------------------------------------------------------------------------------------------
// Header (shared memory). Each group on its own 64-byte cache line(s).
// ------------------------------------------------------------------------------------------
struct RingHeader
{
  // Identity: written by the producer's init before magic (release); read-only afterwards.
  alignas(64) std::atomic<std::uint64_t> magic;
  std::atomic<std::uint32_t> version;
  std::atomic<std::uint32_t> header_size;
  std::atomic<std::uint32_t> slot_size;
  std::atomic<std::uint32_t> capacity;

  // Producer-owned, hot.
  alignas(64) std::atomic<std::uint64_t> producer_session;
  std::atomic<std::uint64_t> head;            // next record index to write
  std::atomic<std::uint64_t> producer_hb;
  std::atomic<std::uint64_t> resume_index;    // head when epoch was last raised
  std::atomic<std::uint32_t> epoch;
  std::atomic<std::uint32_t> fault;           // RingFault

  // Producer-owned counters (cumulative; never reset, not even by begin()).
  alignas(64) std::atomic<std::uint64_t> written;
  std::atomic<std::uint64_t> unwritten;
  std::atomic<std::uint64_t> not_attached;
  std::atomic<std::uint64_t> full_events;
  std::atomic<std::uint64_t> stale_events;
  std::atomic<std::uint64_t> unwritten_at_resume;  // `unwritten` when epoch was last raised

  alignas(64) std::atomic<std::uint64_t> unwritten_by_type[kTypeBuckets];
  alignas(64) std::atomic<std::uint64_t> unwritten_by_type_at_resume[kTypeBuckets];

  // Consumer-owned.
  alignas(64) std::atomic<std::uint64_t> consumer_session;
  std::atomic<std::uint64_t> consumer_hb;
  std::atomic<std::uint64_t> tail;            // next record index to read
};

static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
static_assert(sizeof(std::atomic<std::uint64_t>) == 8 && sizeof(std::atomic<std::uint32_t>) == 4);
static_assert(std::is_standard_layout_v<RingHeader>);
static_assert(offsetof(RingHeader, magic) == 0);
static_assert(offsetof(RingHeader, capacity) == 20);
static_assert(offsetof(RingHeader, producer_session) == 64);
static_assert(offsetof(RingHeader, fault) == 100);
static_assert(offsetof(RingHeader, written) == 128);
static_assert(offsetof(RingHeader, unwritten_by_type) == 192);
static_assert(offsetof(RingHeader, unwritten_by_type_at_resume) == 256);
static_assert(offsetof(RingHeader, consumer_session) == 320);
static_assert(offsetof(RingHeader, tail) == 336);
static_assert(sizeof(RingHeader) == 384 && sizeof(RingHeader) <= kHeaderBytes);

// Read-only snapshot of the header, for diagnostics.
struct RingCounters
{
  std::uint64_t producer_session = 0;
  std::uint64_t consumer_session = 0;
  std::uint64_t head = 0;
  std::uint64_t tail = 0;
  std::uint64_t producer_hb = 0;
  std::uint64_t consumer_hb = 0;
  std::uint32_t epoch = 0;
  RingFault fault = RingFault::kNone;
  std::uint64_t written = 0;
  std::uint64_t unwritten = 0;
  std::uint64_t not_attached = 0;
  std::uint64_t full_events = 0;
  std::uint64_t stale_events = 0;
  std::array<std::uint64_t, kTypeBuckets> unwritten_by_type{};
};

namespace detail
{
inline void store_le16(std::uint8_t * p, std::uint16_t v)
{
  p[0] = static_cast<std::uint8_t>(v);
  p[1] = static_cast<std::uint8_t>(v >> 8);
}
inline std::uint16_t load_le16(const std::uint8_t * p)
{
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}
inline void store_le32(std::uint8_t * p, std::uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    p[i] = static_cast<std::uint8_t>(v >> (8 * i));
  }
}
inline std::uint32_t load_le32(const std::uint8_t * p)
{
  std::uint32_t v = 0;
  for (int i = 3; i >= 0; --i) {
    v = (v << 8) | p[i];
  }
  return v;
}
inline void store_le64(std::uint8_t * p, std::uint64_t v)
{
  for (int i = 0; i < 8; ++i) {
    p[i] = static_cast<std::uint8_t>(v >> (8 * i));
  }
}
inline std::uint64_t load_le64(const std::uint8_t * p)
{
  std::uint64_t v = 0;
  for (int i = 7; i >= 0; --i) {
    v = (v << 8) | p[i];
  }
  return v;
}

// A nonzero seed from std::random_device (setup only, not on hot paths).
inline std::uint64_t random_seed()
{
  std::random_device rd;
  const std::uint64_t v = (std::uint64_t{rd()} << 32) ^ std::uint64_t{rd()};
  return v != 0 ? v : 0x9E3779B97F4A7C15ULL;
}

// splitmix64: fresh nonzero session ids from a seed, no allocation.
inline std::uint64_t next_session(std::uint64_t & state)
{
  for (;;) {
    state += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    z ^= z >> 31;
    if (z != 0) {
      return z;
    }
  }
}

// A session id that differs from `current` (and is nonzero). A restarted side that draws the same
// id as the one already in the header (a fixed seed, or a collision) would otherwise be invisible to
// the other side: hardware check 2026-12-14, where the fake TavSLAM restarted with identical ids
// and neither end of any ring re-synced.
inline std::uint64_t distinct_session(std::uint64_t wanted, std::uint64_t current)
{
  if (wanted != current && wanted != 0) {
    return wanted;
  }
  std::uint64_t state = wanted ^ current ^ 0xD1B54A32D192ED03ULL;
  std::uint64_t s = next_session(state);
  while (s == current) {
    s = next_session(state);
  }
  return s;
}

// Monotonic-time guard: time that goes backwards counts as no time passed.
struct MonoGuard
{
  std::int64_t last = 0;
  bool seen = false;
  std::uint64_t backwards = 0;

  std::int64_t apply(std::int64_t now)
  {
    if (seen && now < last) {
      ++backwards;
      return last;
    }
    seen = true;
    last = now;
    return now;
  }
};
}  // namespace detail

// ------------------------------------------------------------------------------------------
// RingView: geometry and access over any memory (heap in tests, an mmap in production).
// ------------------------------------------------------------------------------------------
class RingView
{
public:
  enum class Status
  {
    kOk,
    kBadArgs,    // null, misaligned, too small, or bad geometry
    kNotReady,   // magic is 0: the producer has not formatted the region yet (retry)
    kMismatch,   // magic, version or sizes differ: RING_VERSION
  };

  static constexpr bool geometry_ok(std::uint32_t slot_size, std::uint32_t capacity)
  {
    return capacity >= 2 && (capacity & (capacity - 1)) == 0 && slot_size % 8 == 0 &&
           slot_size > kSlotHeaderBytes && slot_size <= kSlotHeaderBytes + 0xFFFFu;
  }

  static constexpr std::size_t bytes_for(std::uint32_t slot_size, std::uint32_t capacity)
  {
    return kHeaderBytes + std::size_t{slot_size} * std::size_t{capacity};
  }

  // Producer side. Formats `mem` unless it already holds a compatible ring (same magic, version,
  // header_size, slot_size, capacity), in which case the header is kept as it is, consumer fields
  // and cumulative counters included. *reused tells which.
  Status init(void * mem, std::size_t bytes, std::uint32_t slot_size, std::uint32_t capacity,
    bool * reused = nullptr)
  {
    reset();
    if (mem == nullptr || reinterpret_cast<std::uintptr_t>(mem) % 64 != 0 ||
      !geometry_ok(slot_size, capacity) || bytes < bytes_for(slot_size, capacity))
    {
      return Status::kBadArgs;
    }
    RingHeader * h = std::launder(reinterpret_cast<RingHeader *>(mem));
    const bool compatible = h->magic.load(std::memory_order_acquire) == kMagic &&
      h->version.load(std::memory_order_relaxed) == kRingVersion &&
      h->header_size.load(std::memory_order_relaxed) == kHeaderBytes &&
      h->slot_size.load(std::memory_order_relaxed) == slot_size &&
      h->capacity.load(std::memory_order_relaxed) == capacity;
    if (!compatible) {
      h->magic.store(0, std::memory_order_release);
      h = new (mem) RingHeader;  // placement new: value-initialises every atomic to 0
      h->version.store(kRingVersion, std::memory_order_relaxed);
      h->header_size.store(static_cast<std::uint32_t>(kHeaderBytes), std::memory_order_relaxed);
      h->slot_size.store(slot_size, std::memory_order_relaxed);
      h->capacity.store(capacity, std::memory_order_relaxed);
      h->magic.store(kMagic, std::memory_order_release);
    }
    if (reused != nullptr) {
      *reused = compatible;
    }
    bind(mem, h, slot_size, capacity);
    return Status::kOk;
  }

  // Read-only: validates an existing ring and writes nothing into it.
  Status open(void * mem, std::size_t bytes)
  {
    reset();
    if (mem == nullptr || reinterpret_cast<std::uintptr_t>(mem) % 64 != 0 ||
      bytes < kHeaderBytes)
    {
      return Status::kBadArgs;
    }
    RingHeader * h = std::launder(reinterpret_cast<RingHeader *>(mem));
    const std::uint64_t magic = h->magic.load(std::memory_order_acquire);
    if (magic == 0) {
      return Status::kNotReady;
    }
    const std::uint32_t slot = h->slot_size.load(std::memory_order_relaxed);
    const std::uint32_t cap = h->capacity.load(std::memory_order_relaxed);
    if (magic != kMagic || h->version.load(std::memory_order_relaxed) != kRingVersion ||
      h->header_size.load(std::memory_order_relaxed) != kHeaderBytes ||
      !geometry_ok(slot, cap) || bytes < bytes_for(slot, cap))
    {
      return Status::kMismatch;
    }
    bind(mem, h, slot, cap);
    return Status::kOk;
  }

  // True while the header still shows the identity this view was bound with.
  bool identity_matches() const
  {
    return h_ != nullptr && h_->magic.load(std::memory_order_acquire) == kMagic &&
           h_->version.load(std::memory_order_relaxed) == kRingVersion &&
           h_->header_size.load(std::memory_order_relaxed) == kHeaderBytes &&
           h_->slot_size.load(std::memory_order_relaxed) == slot_size_ &&
           h_->capacity.load(std::memory_order_relaxed) == capacity_;
  }

  // Diagnostics snapshot. Loads only; never attaches and never writes.
  RingCounters peek_counters() const
  {
    RingCounters c;
    if (h_ == nullptr) {
      return c;
    }
    constexpr auto r = std::memory_order_relaxed;
    c.producer_session = h_->producer_session.load(r);
    c.consumer_session = h_->consumer_session.load(r);
    c.head = h_->head.load(r);
    c.tail = h_->tail.load(r);
    c.producer_hb = h_->producer_hb.load(r);
    c.consumer_hb = h_->consumer_hb.load(r);
    c.epoch = h_->epoch.load(r);
    c.fault = static_cast<RingFault>(h_->fault.load(r));
    c.written = h_->written.load(r);
    c.unwritten = h_->unwritten.load(r);
    c.not_attached = h_->not_attached.load(r);
    c.full_events = h_->full_events.load(r);
    c.stale_events = h_->stale_events.load(r);
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      c.unwritten_by_type[i] = h_->unwritten_by_type[i].load(r);
    }
    return c;
  }

  bool valid() const {return h_ != nullptr;}
  RingHeader * header() const {return h_;}
  std::uint32_t slot_size() const {return slot_size_;}
  std::uint32_t capacity() const {return capacity_;}
  std::uint16_t max_payload() const
  {
    return static_cast<std::uint16_t>(slot_size_ - kSlotHeaderBytes);
  }
  std::uint8_t * slot(std::uint64_t index) const
  {
    return slots_ + (index & (std::uint64_t{capacity_} - 1)) * slot_size_;
  }

private:
  void reset()
  {
    h_ = nullptr;
    slots_ = nullptr;
    slot_size_ = 0;
    capacity_ = 0;
  }
  void bind(void * mem, RingHeader * h, std::uint32_t slot_size, std::uint32_t capacity)
  {
    h_ = h;
    slots_ = static_cast<std::uint8_t *>(mem) + kHeaderBytes;
    slot_size_ = slot_size;
    capacity_ = capacity;
  }

  RingHeader * h_ = nullptr;
  std::uint8_t * slots_ = nullptr;
  std::uint32_t slot_size_ = 0;
  std::uint32_t capacity_ = 0;
};

// ------------------------------------------------------------------------------------------
// Producer (one thread)
// ------------------------------------------------------------------------------------------
struct ProducerConfig
{
  std::int64_t t_to_ns = 500'000'000;  // consumer heartbeat timeout (PLACEHOLDER, D2 T_to)
};

enum class WriteResult
{
  kWritten,
  kNotAttached,    // no consumer yet (or not resynced to this session): counted, not a fault
  kFull,           // RING_FULL latched; counted in unwritten
  kStaleConsumer,  // RING_STALE_CONSUMER latched; counted in unwritten
  kTooLong,        // len > max_payload: caller bug, nothing written, counted in too_long()
  kNotBegun,       // begin() not called
};

class Producer
{
public:
  Producer(const RingView & view, ProducerConfig cfg = {})
  : v_(view), h_(view.header()), cfg_(cfg) {}

  // Starts a producer session: producer_session := 0, head and resume_index reset, fault cleared,
  // then the new session is published. The consumer is detached until it resyncs (writes a new
  // consumer_session). Returns false for session 0 or an unbound view.
  bool begin(std::uint64_t session, std::int64_t now_ns)
  {
    if (session == 0 || h_ == nullptr) {
      return false;
    }
    clock_.apply(now_ns);
    session = detail::distinct_session(
      session, h_->producer_session.load(std::memory_order_acquire));
    session_ = session;
    h_->producer_session.store(0, std::memory_order_release);
    h_->head.store(0, std::memory_order_relaxed);
    h_->resume_index.store(0, std::memory_order_relaxed);
    h_->unwritten_at_resume.store(h_->unwritten.load(std::memory_order_relaxed),
      std::memory_order_relaxed);
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      h_->unwritten_by_type_at_resume[i].store(
        h_->unwritten_by_type[i].load(std::memory_order_relaxed), std::memory_order_relaxed);
    }
    epoch_ = h_->epoch.load(std::memory_order_relaxed);
    set_fault(RingFault::kNone);
    head_ = 0;
    attached_ = false;
    detached_cs_ = h_->consumer_session.load(std::memory_order_acquire);
    h_->producer_session.store(session, std::memory_order_release);
    h_->producer_hb.fetch_add(1, std::memory_order_relaxed);
    begun_ = true;
    return true;
  }

  WriteResult write(std::uint16_t type, const std::uint8_t * p, std::uint16_t len,
    std::int64_t now_ns)
  {
    if (!begun_) {
      return WriteResult::kNotBegun;
    }
    if (len > v_.max_payload()) {
      ++too_long_;
      return WriteResult::kTooLong;
    }
    service(now_ns);
    if (!attached_) {
      h_->not_attached.fetch_add(1, std::memory_order_relaxed);
      return WriteResult::kNotAttached;
    }
    if (fault_ != RingFault::kNone) {
      count_unwritten(type);
      return fault_ == RingFault::kFull ? WriteResult::kFull : WriteResult::kStaleConsumer;
    }
    const std::uint64_t tl = h_->tail.load(std::memory_order_acquire);
    if (tl > head_ || head_ - tl > v_.capacity()) {
      // The consumer's tail belongs to an older producer session: it has not resynced yet.
      h_->not_attached.fetch_add(1, std::memory_order_relaxed);
      return WriteResult::kNotAttached;
    }
    if (head_ - tl == v_.capacity()) {
      set_fault(RingFault::kFull);
      h_->full_events.fetch_add(1, std::memory_order_relaxed);
      count_unwritten(type);
      return WriteResult::kFull;
    }
    std::uint8_t * s = v_.slot(head_);
    detail::store_le16(s + kSlotOffType, type);
    detail::store_le16(s + kSlotOffLen, len);
    detail::store_le32(s + kSlotOffEpoch, epoch_);
    detail::store_le64(s + kSlotOffSession, h_->producer_session.load(std::memory_order_relaxed));
    detail::store_le64(s + kSlotOffIndex, head_);
    if (len > 0) {
      std::memcpy(s + kSlotHeaderBytes, p, len);
    }
    ++head_;
    h_->head.store(head_, std::memory_order_release);
    h_->written.fetch_add(1, std::memory_order_relaxed);
    return WriteResult::kWritten;
  }

  // Raise producer_hb (call every 0.1 s) and run the consumer liveness check and the resume rule.
  void heartbeat(std::int64_t now_ns)
  {
    if (!begun_) {
      return;
    }
    service(now_ns);
    h_->producer_hb.fetch_add(1, std::memory_order_relaxed);
  }

  RingFault fault() const {return fault_;}
  bool attached() const {return attached_;}
  std::uint64_t session() const {return session_;}  // the id begin() published (may differ)
  std::uint64_t head() const {return head_;}
  std::uint32_t epoch() const {return epoch_;}
  std::uint64_t too_long() const {return too_long_;}
  std::uint64_t clock_backwards() const {return clock_.backwards;}
  // Free slots as seen now (a producer that may wait, such as a test harness, can poll this).
  std::uint64_t free_slots() const
  {
    const std::uint64_t tl = h_->tail.load(std::memory_order_acquire);
    if (tl > head_ || head_ - tl > v_.capacity()) {
      return 0;
    }
    return v_.capacity() - (head_ - tl);
  }

private:
  void set_fault(RingFault f)
  {
    fault_ = f;
    h_->fault.store(static_cast<std::uint32_t>(f), std::memory_order_release);
  }

  void count_unwritten(std::uint16_t type)
  {
    h_->unwritten.fetch_add(1, std::memory_order_relaxed);
    if (type < kTypeBuckets) {
      h_->unwritten_by_type[type].fetch_add(1, std::memory_order_relaxed);
    }
  }

  void attach_to(std::uint64_t cs, std::int64_t now)
  {
    attached_ = true;
    attached_cs_ = cs;
    last_chb_ = h_->consumer_hb.load(std::memory_order_relaxed);
    chb_change_ns_ = now;
  }

  void service(std::int64_t now_ns)
  {
    const std::int64_t now = clock_.apply(now_ns);
    const std::uint64_t cs = h_->consumer_session.load(std::memory_order_acquire);
    if (cs == 0) {
      attached_ = false;  // clean detach
      detached_cs_ = 0;
    } else if (!attached_) {
      if (cs != detached_cs_) {
        attach_to(cs, now);
      }
    } else if (cs != attached_cs_) {
      attach_to(cs, now);  // consumer restarted: it set tail = head before its new session
    } else {
      const std::uint64_t chb = h_->consumer_hb.load(std::memory_order_relaxed);
      if (chb != last_chb_) {
        last_chb_ = chb;
        chb_change_ns_ = now;
      } else if (now - chb_change_ns_ >= cfg_.t_to_ns && fault_ != RingFault::kStaleConsumer) {
        set_fault(RingFault::kStaleConsumer);
        h_->stale_events.fetch_add(1, std::memory_order_relaxed);
      }
    }
    if (attached_ && fault_ != RingFault::kNone && now - chb_change_ns_ < cfg_.t_to_ns &&
      h_->tail.load(std::memory_order_acquire) == head_)
    {
      resume();
    }
  }

  // Drained and alive: publish the gap (resume index and the unwritten totals at this moment),
  // then raise epoch with release so a consumer that sees the new epoch sees them too.
  void resume()
  {
    h_->resume_index.store(head_, std::memory_order_relaxed);
    h_->unwritten_at_resume.store(h_->unwritten.load(std::memory_order_relaxed),
      std::memory_order_relaxed);
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      h_->unwritten_by_type_at_resume[i].store(
        h_->unwritten_by_type[i].load(std::memory_order_relaxed), std::memory_order_relaxed);
    }
    ++epoch_;
    h_->epoch.store(epoch_, std::memory_order_release);
    set_fault(RingFault::kNone);
  }

  RingView v_;
  RingHeader * h_;
  ProducerConfig cfg_;
  detail::MonoGuard clock_;
  bool begun_ = false;
  bool attached_ = false;
  std::uint64_t attached_cs_ = 0;
  std::uint64_t detached_cs_ = 0;
  std::uint64_t session_ = 0;
  std::uint64_t last_chb_ = 0;
  std::int64_t chb_change_ns_ = 0;
  std::uint64_t head_ = 0;
  std::uint32_t epoch_ = 0;
  RingFault fault_ = RingFault::kNone;
  std::uint64_t too_long_ = 0;
};

// ------------------------------------------------------------------------------------------
// Consumer (one thread)
// ------------------------------------------------------------------------------------------
struct ConsumerConfig
{
  std::int64_t t_to_ns = 500'000'000;  // producer heartbeat timeout (PLACEHOLDER, D2 T_to)
};

enum class AttachResult
{
  kOk,
  kBadArgs,    // session 0, or memory unusable
  kNotReady,   // region not formatted yet, or no producer session yet: retry later
  kVersion,    // magic/version/size mismatch: RING_VERSION latched in fault()
};

enum class ReadStatus
{
  kRecord,
  kEmpty,
  kResync,       // a gap: reset stream state; ReadResult says how many records were lost
  kNoRoom,       // the next record is longer than `cap`; nothing consumed, `len` set
  kNotAttached,  // attach() has not succeeded (or RING_VERSION after a reformat)
};

enum class ResyncCause
{
  kNone,
  kEpochGap,         // full ring or stale consumer recovered: lost records are exact
  kProducerRestart,  // new producer_session: lost is a lower bound (unread old slots not counted)
  kSlotMismatch,     // a slot header did not match (corruption): consumer jumped to head
};

struct ReadResult
{
  ReadStatus status = ReadStatus::kEmpty;
  ResyncCause cause = ResyncCause::kNone;
  // For kResync: records the producer did not write since this consumer's previous resync or
  // attach, in total and for types 0..7.
  std::uint64_t lost = 0;
  std::array<std::uint64_t, kTypeBuckets> lost_by_type{};
};

class Consumer
{
public:
  Consumer(void * mem, std::size_t bytes, ConsumerConfig cfg = {})
  : mem_(mem), bytes_(bytes), cfg_(cfg) {}

  // Points the consumer at a new mapping (after a reopen); detaches until attach() succeeds.
  void rebind(void * mem, std::size_t bytes)
  {
    mem_ = mem;
    bytes_ = bytes;
    attached_ = false;
  }

  // Validates the header, then sets tail = head and writes the new consumer_session.
  AttachResult attach(std::uint64_t session, std::int64_t now_ns)
  {
    const std::int64_t now = clock_.apply(now_ns);
    attached_ = false;
    if (session == 0) {
      return AttachResult::kBadArgs;
    }
    switch (v_.open(mem_, bytes_)) {
      case RingView::Status::kOk:
        break;
      case RingView::Status::kNotReady:
        return AttachResult::kNotReady;
      case RingView::Status::kMismatch:
        fault_ = RingFault::kVersion;
        return AttachResult::kVersion;
      case RingView::Status::kBadArgs:
        return AttachResult::kBadArgs;
    }
    h_ = v_.header();
    const std::uint64_t ps = h_->producer_session.load(std::memory_order_acquire);
    if (ps == 0) {
      return AttachResult::kNotReady;
    }
    rng_ = session;
    if (!snapshot(ps)) {
      return AttachResult::kNotReady;
    }
    publish_session(session);
    last_phb_ = h_->producer_hb.load(std::memory_order_relaxed);
    phb_change_ns_ = now;
    fault_ = RingFault::kNone;
    attached_ = true;
    return AttachResult::kOk;
  }

  // Clean detach: consumer_session := 0, the producer counts not_attached (no fault).
  void detach()
  {
    if (attached_) {
      h_->consumer_session.store(0, std::memory_order_release);
      attached_ = false;
    }
  }

  ReadResult read(std::uint8_t * out, std::size_t cap, std::uint16_t & type, std::uint16_t & len)
  {
    return read_impl(out, cap, type, len, false);
  }

  // Drops the next record without copying it: after kNoRoom, or for a record the caller cannot
  // use. Same checks as read(): a gap returns kResync and drops nothing. On kRecord, `type` and
  // `len` describe the dropped record; it counts in skipped(), not records().
  ReadResult skip(std::uint16_t & type, std::uint16_t & len)
  {
    return read_impl(nullptr, 0, type, len, true);
  }

private:
  ReadResult read_impl(std::uint8_t * out, std::size_t cap, std::uint16_t & type,
    std::uint16_t & len, bool discard)
  {
    ReadResult r;
    if (!attached_) {
      r.status = ReadStatus::kNotAttached;
      return r;
    }
    const std::uint64_t ps = h_->producer_session.load(std::memory_order_acquire);
    if (ps != my_ps_) {
      if (ps == 0) {
        return r;  // producer inside begin(): empty for now
      }
      return resync_producer(ps);
    }
    // The producer raises epoch only once the ring is drained (tail == head), so an epoch change
    // is always seen at the boundary: tail == resume_index.
    const std::uint32_t ep = h_->epoch.load(std::memory_order_acquire);
    if (ep != my_epoch_) {
      return resync_epoch(ep);
    }
    const std::uint64_t hd = h_->head.load(std::memory_order_acquire);
    if (hd <= tail_) {
      return r;
    }
    if (hd - tail_ > v_.capacity()) {
      return resync_mismatch();
    }
    const std::uint8_t * s = v_.slot(tail_);
    const std::uint16_t s_type = detail::load_le16(s + kSlotOffType);
    const std::uint16_t s_len = detail::load_le16(s + kSlotOffLen);
    const std::uint32_t s_epoch = detail::load_le32(s + kSlotOffEpoch);
    const std::uint64_t s_session = detail::load_le64(s + kSlotOffSession);
    const std::uint64_t s_index = detail::load_le64(s + kSlotOffIndex);
    if (s_session != my_ps_ || s_index != tail_ || s_len > v_.max_payload()) {
      return resync_mismatch();
    }
    if (s_epoch != my_epoch_) {
      if (h_->epoch.load(std::memory_order_acquire) != my_epoch_) {
        return r;  // the producer resumed after my epoch load; the next call resyncs
      }
      return resync_mismatch();
    }
    if (!discard && s_len > cap) {
      r.status = ReadStatus::kNoRoom;
      len = s_len;
      return r;
    }
    if (!discard && s_len > 0) {
      std::memcpy(out, s + kSlotHeaderBytes, s_len);
    }
    type = s_type;
    len = s_len;
    ++tail_;
    h_->tail.store(tail_, std::memory_order_release);
    if (discard) {
      ++skipped_;
    } else {
      ++records_;
    }
    r.status = ReadStatus::kRecord;
    return r;
  }

public:
  // For state rows: reads everything available and leaves the newest record in `out`. Returns
  // kRecord if at least one record was read; a kResync (or kNoRoom) is returned at once, and the
  // caller calls again.
  ReadResult read_newest(std::uint8_t * out, std::size_t cap, std::uint16_t & type,
    std::uint16_t & len, std::uint64_t * skipped = nullptr)
  {
    bool got = false;
    std::uint64_t n = 0;
    for (;;) {
      ReadResult r = read(out, cap, type, len);
      if (r.status == ReadStatus::kRecord) {
        got = true;
        ++n;
        continue;
      }
      if (r.status == ReadStatus::kEmpty && got) {
        r.status = ReadStatus::kRecord;
      }
      if (skipped != nullptr) {
        *skipped = n > 0 ? n - 1 : 0;
      }
      return r;
    }
  }

  // Raise consumer_hb (call every 0.1 s). Same thread as every other Consumer call: it touches the
  // clock guard and the attach state, and a reopen rebinds the header, so calling it from another
  // thread is a data race. If the reading thread stalls for t_to, the producer reports
  // RING_STALE_CONSUMER; that is the v1 contract.
  void heartbeat(std::int64_t now_ns)
  {
    clock_.apply(now_ns);
    if (attached_) {
      h_->consumer_hb.fetch_add(1, std::memory_order_relaxed);
    }
  }

  // True when producer_hb has not changed for t_to on this consumer's clock (RING_STALE_PRODUCER
  // in fault()). The caller should then reopen the name: the producer may have recreated it.
  bool producer_stale(std::int64_t now_ns)
  {
    const std::int64_t now = clock_.apply(now_ns);
    if (!attached_) {
      return false;
    }
    const std::uint64_t phb = h_->producer_hb.load(std::memory_order_relaxed);
    if (phb != last_phb_) {
      last_phb_ = phb;
      phb_change_ns_ = now;
    }
    const bool stale = now - phb_change_ns_ >= cfg_.t_to_ns;
    if (stale) {
      fault_ = RingFault::kStaleProducer;
    } else if (fault_ == RingFault::kStaleProducer) {
      fault_ = RingFault::kNone;
    }
    return stale;
  }

  bool attached() const {return attached_;}
  RingFault fault() const {return fault_;}
  std::uint64_t session() const {return my_cs_;}
  std::uint64_t tail() const {return tail_;}
  std::uint64_t records() const {return records_;}
  std::uint64_t skipped() const {return skipped_;}
  std::uint64_t resyncs() const {return resyncs_;}
  std::uint64_t lost_total() const {return lost_total_;}
  std::uint64_t clock_backwards() const {return clock_.backwards;}
  const RingView & view() const {return v_;}

private:
  // Consistent (epoch, head, unwritten) snapshot under one producer session. Counters are loaded
  // before head, so a record refused after this point is reported in the next gap.
  bool snapshot(std::uint64_t ps)
  {
    for (int tries = 0; tries < 64; ++tries) {
      const std::uint32_t e1 = h_->epoch.load(std::memory_order_acquire);
      // Seqlock-style read: every load in between is acquire, so the re-check of epoch and
      // session below cannot be performed before them (no fence: TSan does not model fences).
      const std::uint64_t uw = h_->unwritten.load(std::memory_order_acquire);
      std::array<std::uint64_t, kTypeBuckets> by{};
      for (std::size_t i = 0; i < kTypeBuckets; ++i) {
        by[i] = h_->unwritten_by_type[i].load(std::memory_order_acquire);
      }
      const std::uint64_t hd = h_->head.load(std::memory_order_acquire);
      const std::uint32_t e2 = h_->epoch.load(std::memory_order_relaxed);
      const std::uint64_t ps2 = h_->producer_session.load(std::memory_order_relaxed);
      if (e1 == e2 && ps2 == ps) {
        my_ps_ = ps;
        my_epoch_ = e1;
        tail_ = hd;
        h_->tail.store(hd, std::memory_order_release);
        seen_uw_ = uw;
        seen_by_ = by;
        return true;
      }
    }
    return false;
  }

  void publish_session(std::uint64_t cs)
  {
    cs = detail::distinct_session(cs, h_->consumer_session.load(std::memory_order_acquire));
    my_cs_ = cs;
    h_->consumer_session.store(cs, std::memory_order_release);
  }

  ReadResult resync_epoch(std::uint32_t ep)
  {
    ReadResult r;
    const std::uint64_t ri = h_->resume_index.load(std::memory_order_acquire);
    const std::uint64_t uar = h_->unwritten_at_resume.load(std::memory_order_acquire);
    std::array<std::uint64_t, kTypeBuckets> by{};
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      by[i] = h_->unwritten_by_type_at_resume[i].load(std::memory_order_acquire);
    }
    if (h_->epoch.load(std::memory_order_relaxed) != ep) {
      return r;  // raised again while reading: empty now, the next call reads a stable set
    }
    r.lost = uar >= seen_uw_ ? uar - seen_uw_ : 0;
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      r.lost_by_type[i] = by[i] >= seen_by_[i] ? by[i] - seen_by_[i] : 0;
    }
    seen_uw_ = uar > seen_uw_ ? uar : seen_uw_;
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      seen_by_[i] = by[i] > seen_by_[i] ? by[i] : seen_by_[i];
    }
    if (tail_ < ri) {
      // Unread records before the boundary. This producer never does that (it raises epoch only
      // when drained), but if a header ever says so they are counted, never skipped silently.
      r.lost += ri - tail_;
      tail_ = ri;
      h_->tail.store(tail_, std::memory_order_release);
    }
    my_epoch_ = ep;
    return finish_resync(r, ResyncCause::kEpochGap);
  }

  ReadResult resync_producer(std::uint64_t ps)
  {
    ReadResult r;
    if (!v_.identity_matches()) {
      fault_ = RingFault::kVersion;
      attached_ = false;
      r.status = ReadStatus::kNotAttached;
      return r;
    }
    const std::uint64_t old_uw = seen_uw_;
    const auto old_by = seen_by_;
    if (!snapshot(ps)) {
      return r;
    }
    r.lost = seen_uw_ >= old_uw ? seen_uw_ - old_uw : 0;
    for (std::size_t i = 0; i < kTypeBuckets; ++i) {
      r.lost_by_type[i] = seen_by_[i] >= old_by[i] ? seen_by_[i] - old_by[i] : 0;
    }
    publish_session(detail::next_session(rng_));
    return finish_resync(r, ResyncCause::kProducerRestart);
  }

  ReadResult resync_mismatch()
  {
    ReadResult r;
    ++mismatches_;
    const std::uint64_t hd = h_->head.load(std::memory_order_acquire);
    tail_ = hd;
    h_->tail.store(hd, std::memory_order_release);
    return finish_resync(r, ResyncCause::kSlotMismatch);
  }

  ReadResult finish_resync(ReadResult r, ResyncCause cause)
  {
    r.status = ReadStatus::kResync;
    r.cause = cause;
    ++resyncs_;
    lost_total_ += r.lost;
    return r;
  }

  void * mem_;
  std::size_t bytes_;
  ConsumerConfig cfg_;
  RingView v_;
  RingHeader * h_ = nullptr;
  detail::MonoGuard clock_;
  bool attached_ = false;
  RingFault fault_ = RingFault::kNone;
  std::uint64_t rng_ = 0;
  std::uint64_t my_cs_ = 0;
  std::uint64_t my_ps_ = 0;
  std::uint32_t my_epoch_ = 0;
  std::uint64_t tail_ = 0;
  std::uint64_t seen_uw_ = 0;
  std::array<std::uint64_t, kTypeBuckets> seen_by_{};
  std::uint64_t last_phb_ = 0;
  std::int64_t phb_change_ns_ = 0;
  std::uint64_t records_ = 0;
  std::uint64_t skipped_ = 0;
  std::uint64_t resyncs_ = 0;
  std::uint64_t lost_total_ = 0;
  std::uint64_t mismatches_ = 0;
};

// ------------------------------------------------------------------------------------------
// ShmRegion: POSIX shared memory (plain names under /dev/shm, e.g. "/spine.data"). Works between
// host processes and between containers that share an IPC namespace or /dev/shm; nothing here
// assumes one container. Setup code: syscalls only, no heap.
// ------------------------------------------------------------------------------------------
class ShmRegion
{
public:
  ShmRegion() = default;
  ~ShmRegion() {close();}
  ShmRegion(const ShmRegion &) = delete;
  ShmRegion & operator=(const ShmRegion &) = delete;
  ShmRegion(ShmRegion && o) noexcept {take(o);}
  ShmRegion & operator=(ShmRegion && o) noexcept
  {
    if (this != &o) {
      close();
      take(o);
    }
    return *this;
  }

  // Producer: create the name (or reopen it), grow it to at least `bytes`, map it read-write.
  // Never shrinks an existing object (a consumer may still have it mapped).
  bool create_or_open(const char * name, std::size_t bytes, mode_t mode = 0600)
  {
    close();
    const int fd = ::shm_open(name, O_RDWR | O_CREAT, mode);
    if (fd < 0) {
      return fail();
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0) {
      return fail_close(fd);
    }
    if (static_cast<std::size_t>(st.st_size) < bytes &&
      ::ftruncate(fd, static_cast<off_t>(bytes)) != 0)
    {
      return fail_close(fd);
    }
    return map(fd, bytes);
  }

  // Consumer: open an existing name read-write (the consumer line is written), map all of it.
  bool open_existing(const char * name)
  {
    close();
    const int fd = ::shm_open(name, O_RDWR, 0);
    if (fd < 0) {
      return fail();
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0) {
      return fail_close(fd);
    }
    if (static_cast<std::size_t>(st.st_size) < kHeaderBytes) {
      errno = EAGAIN;  // created but not sized yet
      return fail_close(fd);
    }
    return map(fd, static_cast<std::size_t>(st.st_size));
  }

  static bool unlink(const char * name) {return ::shm_unlink(name) == 0;}

  void close()
  {
    if (mem_ != nullptr) {
      ::munmap(mem_, size_);
    }
    mem_ = nullptr;
    size_ = 0;
  }

  void * data() const {return mem_;}
  std::size_t size() const {return size_;}
  bool is_open() const {return mem_ != nullptr;}
  int error() const {return err_;}

private:
  bool map(int fd, std::size_t bytes)
  {
    void * m = ::mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);  // the mapping keeps the object alive
    if (m == MAP_FAILED) {
      return fail();
    }
    mem_ = m;
    size_ = bytes;
    err_ = 0;
    return true;
  }
  bool fail()
  {
    err_ = errno;
    return false;
  }
  bool fail_close(int fd)
  {
    err_ = errno;
    ::close(fd);
    return false;
  }
  void take(ShmRegion & o)
  {
    mem_ = o.mem_;
    size_ = o.size_;
    err_ = o.err_;
    o.mem_ = nullptr;
    o.size_ = 0;
  }

  void * mem_ = nullptr;
  std::size_t size_ = 0;
  int err_ = 0;
};

}  // namespace spine::shm
