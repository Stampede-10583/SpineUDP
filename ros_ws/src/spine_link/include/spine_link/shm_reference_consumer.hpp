// Reference consumer for TavSLAM (docs/shm-ring.md; Aiden's approval note of 2026-12-13).
// Header-only, ROS-free. Opens /spine.data and /spine.session (plain POSIX shm names under
// /dev/shm: works between host processes or containers that share IPC, nothing assumes one
// container), attaches, polls, decodes Stream 3 and Stream 4 datagrams with protocol.hpp and the
// session row with session_rows.hpp, and treats every ring kResync (and every reopen) as a gap:
// stream state is reset and request_n is raised with request_reason = RING_RESYNC (5), so
// TavSLAM asks the Spine node for a new session start.
//
// Use (one thread; time is the caller's CLOCK_MONOTONIC ns, used for heartbeats and retries only):
//   struct H {
//     void on_stream3(const spine::protocol::TriggerPacket &);
//     void on_trigger(std::int64_t trigger_seq, double rio_ts);     // each new trigger, oldest first
//     void on_stream4(const spine::protocol::RawOdometryPacket &);
//     void on_session_row(const spine::session::SpineSessionRow &);  // newest row read this poll
//     void on_gap(spine::shm::ReferenceConsumer<H>::Ring, const spine::shm::ReadResult &, bool reopen);
//   };
//   ReferenceConsumer<H> rc(handler, {});
//   loop: rc.poll(now_ns); ... rc.fill_status(status_row);   // copy request_n / reason out
//
// The trigger walk is the Stream 3 read rule (entries 4 down to 0, newer than the last delivered)
// with the same restart test as spine::TriggerTable. No allocation after construction; no locks.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "spine_link/protocol.hpp"
#include "spine_link/ring_records.hpp"
#include "spine_link/session_rows.hpp"
#include "spine_link/shm_ring.hpp"

namespace spine::shm
{

struct ReferenceConsumerConfig
{
  const char * data_name = ring::kDataRing;
  const char * session_name = ring::kSpineSessionRing;
  std::int64_t t_to_ns = 500'000'000;       // producer heartbeat timeout -> reopen (PLACEHOLDER)
  std::int64_t hb_period_ns = 100'000'000;  // consumer heartbeat period
  std::int64_t retry_ns = 100'000'000;      // open/attach retry interval while not attached
  std::uint32_t max_records_per_poll = 256;
  // Consumer session ids are drawn from this. 0 (the default) = a fresh random seed at every
  // construction (std::random_device). Never pass a fixed value in production: a restart that
  // reuses ids is invisible to the producer (hardware check 2026-12-14). Tests may fix it.
  std::uint64_t seed = 0;
};

template<class Handler>
class ReferenceConsumer
{
public:
  enum class Ring { kData = 0, kSession = 1 };

  ReferenceConsumer(Handler & handler, ReferenceConsumerConfig cfg)
  : h_(handler), cfg_(cfg), rng_(cfg.seed != 0 ? cfg.seed : detail::random_seed()),
    data_(cfg.data_name, ring::kDataSlotPayload, cfg.t_to_ns),
    session_(cfg.session_name, spine::session::kSpineRowSize, cfg.t_to_ns) {}

  // One poll: (re)open and attach what is not attached, heartbeat, reopen a ring whose producer
  // went stale, drain the data ring (up to max_records_per_poll) and read the newest session row.
  // Returns the number of records handled.
  std::uint32_t poll(std::int64_t now_ns)
  {
    service(data_, Ring::kData, now_ns);
    service(session_, Ring::kSession, now_ns);
    std::uint32_t n = 0;
    if (data_.consumer.attached()) {
      n += drain_data();
    }
    if (session_.consumer.attached()) {
      n += read_session();
    }
    return n;
  }

  // Copy the gap request into TavSLAM's outgoing status row.
  void fill_status(spine::session::TavslamStatusRow & row) const
  {
    row.request_n = request_n_;
    row.request_reason = request_reason_;
  }

  bool attached(Ring r) const {return port(r).consumer.attached();}
  RingFault fault(Ring r) const {return port(r).fault;}
  std::uint64_t reopens(Ring r) const {return port(r).reopens;}
  std::uint64_t open_attempts(Ring r) const {return port(r).open_attempts;}
  std::uint64_t gaps(Ring r) const {return port(r).gaps;}
  std::uint64_t lost(Ring r) const {return port(r).lost;}
  std::int64_t request_n() const {return request_n_;}
  std::uint32_t request_reason() const {return request_reason_;}
  std::uint64_t stream3_records() const {return stream3_;}
  std::uint64_t stream4_records() const {return stream4_;}
  std::uint64_t session_rows() const {return rows_;}
  std::uint64_t decode_errors() const {return decode_errors_;}
  std::uint64_t unknown_types() const {return unknown_types_;}
  std::uint64_t raw_seq_gaps() const {return raw_seq_gaps_;}        // Stream 4 seq jumps (UDP loss)
  std::uint64_t trigger_restarts() const {return trigger_restarts_;}

private:
  struct Port
  {
    Port(const char * n, std::size_t min_payload_, std::int64_t t_to)
    : name(n), min_payload(min_payload_), consumer(nullptr, 0, ConsumerConfig{t_to}) {}
    const char * name;
    std::size_t min_payload;
    ShmRegion region;
    Consumer consumer;
    RingFault fault = RingFault::kNone;
    bool ever_attached = false;
    bool retry_armed = false;
    std::int64_t next_retry_ns = 0;
    std::int64_t next_hb_ns = 0;
    std::uint64_t reopens = 0;
    std::uint64_t open_attempts = 0;
    std::uint64_t gaps = 0;
    std::uint64_t lost = 0;
    bool stale_seen = false;      // the last detach was for a stale producer
    RingCounters at_stale{};      // header as it was then
  };

  const Port & port(Ring r) const {return r == Ring::kData ? data_ : session_;}

  void service(Port & p, Ring which, std::int64_t now)
  {
    if (!p.consumer.attached()) {
      if (p.retry_armed && now < p.next_retry_ns) {
        return;
      }
      p.retry_armed = true;
      p.next_retry_ns = now + cfg_.retry_ns;
      try_open(p, which, now);
      return;
    }
    if (now >= p.next_hb_ns) {
      p.consumer.heartbeat(now);
      p.next_hb_ns = now + cfg_.hb_period_ns;
    }
    if (p.consumer.producer_stale(now)) {
      // The producer may have recreated the name: drop this mapping and open it again.
      p.at_stale = p.consumer.view().peek_counters();
      p.stale_seen = true;
      p.consumer.detach();
      p.region.close();
      p.consumer.rebind(nullptr, 0);
      p.fault = RingFault::kStaleProducer;
      p.retry_armed = false;
      try_open(p, which, now);
    } else if (p.fault == RingFault::kStaleProducer) {
      // Reattached after a stale detach. Clear the fault only once the producer shows life (a new
      // session, a new heartbeat or a new record); reattaching to the same dead producer keeps
      // RING_STALE_PRODUCER latched (review 2026-12-13: it used to clear on the next poll).
      const RingCounters c = p.consumer.view().peek_counters();
      if (!p.stale_seen || c.producer_session != p.at_stale.producer_session ||
        c.producer_hb != p.at_stale.producer_hb || c.head != p.at_stale.head)
      {
        p.fault = RingFault::kNone;
        p.stale_seen = false;
      }
    }
  }

  void try_open(Port & p, Ring which, std::int64_t now)
  {
    ++p.open_attempts;
    if (!p.region.open_existing(p.name)) {
      return;  // not created yet (normal before the companion starts)
    }
    p.consumer.rebind(p.region.data(), p.region.size());
    const AttachResult a = p.consumer.attach(detail::next_session(rng_), now);
    if (a == AttachResult::kOk && p.consumer.view().max_payload() < p.min_payload) {
      p.consumer.detach();
      p.consumer.rebind(nullptr, 0);
      p.region.close();
      p.fault = RingFault::kVersion;  // slots too small for this ring's records
      return;
    }
    if (a != AttachResult::kOk) {
      if (a == AttachResult::kVersion) {
        p.fault = RingFault::kVersion;
      }
      p.consumer.rebind(nullptr, 0);
      p.region.close();
      return;
    }
    p.next_hb_ns = now;
    if (p.stale_seen) {
      // Same dead producer, nothing written since: not a gap (avoids raising request_n every
      // t_to while the companion is down). Anything else (new session, new records, a new
      // heartbeat) is a reopen and a gap.
      const RingCounters c = p.consumer.view().peek_counters();
      if (c.producer_session == p.at_stale.producer_session &&
        c.producer_hb == p.at_stale.producer_hb && c.head == p.at_stale.head)
      {
        return;
      }
    }
    p.stale_seen = false;
    p.fault = RingFault::kNone;
    if (p.ever_attached) {
      ++p.reopens;
      ReadResult r;
      r.status = ReadStatus::kResync;
      r.cause = ResyncCause::kProducerRestart;
      gap(p, which, r, true);
    }
    p.ever_attached = true;
  }

  void gap(Port & p, Ring which, const ReadResult & r, bool reopen)
  {
    ++p.gaps;
    p.lost += r.lost;
    if (which == Ring::kData) {
      reset_streams();
    }
    ++request_n_;
    request_reason_ = spine::session::kRequestReasonRingResync;
    h_.on_gap(which, r, reopen);
  }

  void reset_streams()
  {
    have_raw_seq_ = false;
    last_trigger_seq_ = protocol::kEmptyTriggerSeq;
    last_trigger_ts_ = 0.0;
  }

  std::uint32_t drain_data()
  {
    std::uint32_t n = 0;
    while (n < cfg_.max_records_per_poll) {
      std::uint16_t type = 0;
      std::uint16_t len = 0;
      const ReadResult r = data_.consumer.read(buf_, sizeof(buf_), type, len);
      if (r.status == ReadStatus::kRecord) {
        ++n;
        handle_data(type, len);
      } else if (r.status == ReadStatus::kResync) {
        gap(data_, Ring::kData, r, false);
      } else if (r.status == ReadStatus::kNotAttached) {
        data_.fault = data_.consumer.fault();
        break;
      } else {
        break;  // kEmpty, or kNoRoom (cannot happen: buf_ holds any slot)
      }
    }
    return n;
  }

  void handle_data(std::uint16_t type, std::uint16_t len)
  {
    if (type == ring::kStream4) {
      const std::optional<protocol::RawOdometryPacket> p =
        protocol::decode_raw_odometry(buf_, len, protocol::kRawRobotModuleCount);
      if (!p) {
        ++decode_errors_;
        return;
      }
      ++stream4_;
      if (have_raw_seq_ && p->seq != last_raw_seq_ + 1) {
        ++raw_seq_gaps_;
      }
      have_raw_seq_ = true;
      last_raw_seq_ = p->seq;
      h_.on_stream4(*p);
    } else if (type == ring::kStream3) {
      const std::optional<protocol::TriggerPacket> p = protocol::decode_trigger(buf_, len);
      if (!p) {
        ++decode_errors_;
        return;
      }
      ++stream3_;
      h_.on_stream3(*p);
      walk_triggers(*p);
    } else {
      ++unknown_types_;
    }
  }

  void walk_triggers(const protocol::TriggerPacket & p)
  {
    const protocol::TriggerEntry & newest = p.entries[0];
    if (newest.trigger_seq == protocol::kEmptyTriggerSeq) {
      return;
    }
    if (last_trigger_seq_ != protocol::kEmptyTriggerSeq) {
      const std::int64_t s0 = newest.trigger_seq;
      const double t0 = newest.timestamp;
      const bool restarted =
        s0 < last_trigger_seq_ - static_cast<std::int64_t>(protocol::kTrigEntryCount) ||
        (s0 <= last_trigger_seq_ && t0 > last_trigger_ts_) ||
        (s0 > last_trigger_seq_ && t0 < last_trigger_ts_);
      if (restarted) {
        ++trigger_restarts_;
        last_trigger_seq_ = protocol::kEmptyTriggerSeq;
      }
    }
    // A duplicate or older packet delivers nothing: every entry is <= last_trigger_seq_.
    for (std::size_t k = protocol::kTrigEntryCount; k-- > 0; ) {
      const protocol::TriggerEntry & e = p.entries[k];
      if (e.trigger_seq <= last_trigger_seq_) {
        continue;
      }
      last_trigger_seq_ = e.trigger_seq;
      last_trigger_ts_ = e.timestamp;
      h_.on_trigger(e.trigger_seq, e.timestamp);  // ONE TRUE CLOCK: the RIO's float64, verbatim
    }
  }

  std::uint32_t read_session()
  {
    std::uint16_t type = 0;
    std::uint16_t len = 0;
    for (int guard = 0; guard < 4; ++guard) {
      const ReadResult r = session_.consumer.read_newest(buf_, sizeof(buf_), type, len);
      if (r.status == ReadStatus::kResync) {
        gap(session_, Ring::kSession, r, false);
        continue;
      }
      if (r.status == ReadStatus::kNotAttached) {
        session_.fault = session_.consumer.fault();
      }
      if (r.status != ReadStatus::kRecord) {
        return 0;
      }
      if (type != ring::kSpineSessionRow) {
        ++unknown_types_;
        return 0;
      }
      const std::optional<spine::session::SpineSessionRow> row =
        spine::session::decode_spine_session_row(buf_, len);
      if (!row) {
        ++decode_errors_;
        return 0;
      }
      ++rows_;
      h_.on_session_row(*row);
      return 1;
    }
    return 0;
  }

  Handler & h_;
  ReferenceConsumerConfig cfg_;
  std::uint64_t rng_;
  Port data_;
  Port session_;
  alignas(8) std::uint8_t buf_[kSlotHeaderBytes + 0xFFFF] = {};
  std::int64_t request_n_ = 0;
  std::uint32_t request_reason_ = 0;
  bool have_raw_seq_ = false;
  std::int64_t last_raw_seq_ = 0;
  std::int64_t last_trigger_seq_ = protocol::kEmptyTriggerSeq;
  double last_trigger_ts_ = 0.0;
  std::uint64_t stream3_ = 0;
  std::uint64_t stream4_ = 0;
  std::uint64_t rows_ = 0;
  std::uint64_t decode_errors_ = 0;
  std::uint64_t unknown_types_ = 0;
  std::uint64_t raw_seq_gaps_ = 0;
  std::uint64_t trigger_restarts_ = 0;
};

}  // namespace spine::shm
