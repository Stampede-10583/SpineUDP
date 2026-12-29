#include "spine_link/session_core.hpp"

#include <bit>
#include <cmath>

namespace spine::session
{

namespace
{
constexpr bool duration_ok(std::int64_t d) {return d > 0 && d <= kMaxDurationNs;}
constexpr std::int64_t as_i64(std::uint64_t v) {return std::bit_cast<std::int64_t>(v);}
constexpr std::uint64_t as_u64(std::int64_t v) {return std::bit_cast<std::uint64_t>(v);}
}  // namespace

bool Config::valid() const
{
  return duration_ok(t_hb_ns) && duration_ok(t_to_ns) && duration_ok(t_stale_ns) &&
         duration_ok(t_req_ns) && duration_ok(t_confirm_ns) && duration_ok(t_bo0_ns) &&
         duration_ok(t_bo_max_ns) && duration_ok(t_stable_ns) && duration_ok(t_fault_ns) &&
         t_hb_ns < t_to_ns && t_to_ns < t_stable_ns && t_bo0_ns <= t_bo_max_ns &&
         cap_per_minute >= 1 && cap_per_minute <= kMaxCapPerMinute && fault_failures >= 1 &&
         gap_k >= 1 && gap_k <= 255 && std::isfinite(trigger_period_s) && trigger_period_s > 0.0;
}

SessionCore::SessionCore(const Config & cfg, std::uint64_t rng_seed, std::uint64_t node_instance)
: cfg_(cfg.valid() ? cfg : Config{}),
  config_valid_(cfg.valid()),
  rng_(rng_seed),
  node_instance_(node_instance)
{
  rebuild_rows();
}

// ------------------------------------------------------------------------------------------
// Inputs
// ------------------------------------------------------------------------------------------
std::int64_t SessionCore::clamp_now(std::int64_t now_ns)
{
  // Monotonic by contract; if it ever goes back, no time passes (never a negative duration).
  if (have_now_ && now_ns < last_now_) {
    ++counters_.clock_backwards;
    return last_now_;
  }
  have_now_ = true;
  last_now_ = now_ns;
  return now_ns;
}

void SessionCore::on_rio_row(const RioRow & row, std::int64_t now_ns)
{
  const std::int64_t now = clamp_now(now_ns);
  bool taken = false;
  if (row.rio_sid == 0) {
    ++counters_.rows_ignored;
  } else if (!rio_known_ || row.rio_sid != rio_sid_) {
    // A new robot-program run. Its first row only seeds the heartbeat (A1).
    const bool restart = rio_known_;
    rio_known_ = true;
    rio_sid_ = row.rio_sid;
    rio_hb_ = row.hb;
    rio_rise_seen_ = false;
    rio_ = row;
    rio_content_valid_ = true;
    taken = true;
    if (restart) {
      ++counters_.rio_restarts;
      if (state_ == State::kLive) {
        end_live(Reason::kRioRestart, now);
      } else {
        abandon_attempt(now);
      }
    }
  } else if (row.hb >= rio_hb_) {
    if (row.hb > rio_hb_) {
      rio_hb_ = row.hb;
      rio_rise_seen_ = true;
      rio_rise_ns_ = now;
    }
    rio_ = row;  // same hb: content only, no refresh (A5)
    rio_content_valid_ = true;
    taken = true;
  } else {
    ++counters_.rows_ignored;
  }

  // Echo of our heartbeat counts only for the current orin_sid.
  if (taken && orin_sid_ != 0 && rio_.echo_orin_sid == as_i64(orin_sid_) &&
    (!echo_seen_ || rio_.echo_orin_hb > echo_hb_))
  {
    echo_seen_ = true;
    echo_hb_ = rio_.echo_orin_hb;
    echo_rise_ns_ = now;
  }
  settle(now);
  rebuild_rows();
}

void SessionCore::on_rio_absent(std::int64_t now_ns)
{
  const std::int64_t now = clamp_now(now_ns);
  rio_rise_seen_ = false;
  rio_content_valid_ = false;
  settle(now);
  rebuild_rows();
}

void SessionCore::on_tavslam_status(const TavslamStatusRow & row, std::int64_t now_ns)
{
  const std::int64_t now = clamp_now(now_ns);
  if (row.tavslam_instance == 0) {
    ++counters_.rows_ignored;
  } else if (!tav_known_ || row.tavslam_instance != tav_instance_ ||
    row.counter < tav_counter_)
  {
    // A counter that goes backwards under the same instance id is a restart too (an id reused
    // by a fixed seed; hardware check 2026-12-14). Rows arrive in order on the ring, so a lower
    // counter cannot be a reordered old row.
    const bool restart = tav_known_;
    tav_known_ = true;
    tav_instance_ = row.tavslam_instance;
    tav_counter_ = row.counter;
    tav_rise_seen_ = false;
    tav_request_n_ = row.request_n;
    tav_request_raised_ = false;
    tav_ = row;
    if (restart) {
      ++counters_.tavslam_restarts;
      if (state_ == State::kLive) {
        end_live(Reason::kTavslamRestart, now);
      } else {
        abandon_attempt(now);
      }
    }
  } else if (row.counter > tav_counter_) {
    tav_counter_ = row.counter;
    tav_rise_seen_ = true;
    tav_rise_ns_ = now;
    if (row.request_n > tav_request_n_) {
      tav_request_n_ = row.request_n;
      tav_request_raised_ = true;
    }
    tav_ = row;
  }
  // Same counter: a duplicate, ignored completely (A5).
  settle(now);
  rebuild_rows();
}

void SessionCore::on_trigger(std::int64_t trigger_seq, double ts)
{
  if (hist_count_ > 0 && trigger_seq <= newest_seq()) {
    return;
  }
  hist_seq_[hist_head_] = trigger_seq;
  hist_bits_[hist_head_] = std::bit_cast<std::uint64_t>(ts);
  hist_head_ = (hist_head_ + 1) % kHistorySize;
  if (hist_count_ < kHistorySize) {
    ++hist_count_;
  }
  settle(last_now_);
  rebuild_rows();
}

void SessionCore::on_stream3_restart(std::int64_t now_ns)
{
  const std::int64_t now = clamp_now(now_ns);
  hist_head_ = 0;
  hist_count_ = 0;
  if (state_ == State::kLive) {
    end_live(Reason::kStream3Restart, now);
  } else {
    abandon_attempt(now);
  }
  settle(now);
  rebuild_rows();
}

void SessionCore::set_ring_fault(Fault f)
{
  ring_fault_ = f;
  rebuild_rows();
}

void SessionCore::advance(std::int64_t now_ns)
{
  const std::int64_t now = clamp_now(now_ns);
  if (!hb_started_) {
    hb_started_ = true;
    hb_ = 1;
    hb_next_ns_ = now + cfg_.t_hb_ns;
  } else if (now >= hb_next_ns_) {
    ++hb_;
    hb_next_ns_ += cfg_.t_hb_ns;
    if (now >= hb_next_ns_) {
      hb_next_ns_ = now + cfg_.t_hb_ns;  // a jump: +1 only, re-anchor the grid (no burst)
    }
  }
  settle(now);
  rebuild_rows();
}

// ------------------------------------------------------------------------------------------
// State machine
// ------------------------------------------------------------------------------------------
void SessionCore::settle(std::int64_t now)
{
  for (int i = 0; i < 8 && step_once(now); ++i) {
  }
  tav_request_raised_ = false;  // acted on only in LIVE (A9)
  update_fault_timers(now);
}

bool SessionCore::step_once(std::int64_t now)
{
  const State before = state_;
  const bool before_published = published_;
  if (!tav_ready_at(now)) {
    if (state_ != State::kNotReady) {
      if (state_ == State::kLive) {
        end_live(Reason::kTavslamStale, now);
      }
      go(State::kNotReady, now);
    }
  } else if (!rio_fresh_at(now)) {
    if (state_ != State::kWaitRio) {
      if (state_ == State::kLive) {
        end_live(Reason::kRioStale, now);
      }
      go(State::kWaitRio, now);
    }
  } else {
    switch (state_) {
      case State::kNotReady:
      case State::kWaitRio:
        enter_requesting(now);
        break;
      case State::kRequesting:
        if (!published_) {
          if (may_request(now)) {
            publish_request(now);
          }
        } else if (answer_valid()) {
          start_seq_ = rio_.start_seq;
          start_bits_ = rio_.start_bits;
          go(State::kMatching, now);
        } else if (now - request_ns_ > cfg_.t_req_ns) {
          fail(Reason::kNoAnswer, now);
        }
        break;
      case State::kMatching:
        evaluate_match(now);
        break;
      case State::kConfirming:
        evaluate_confirm(now);
        break;
      case State::kLive:
        evaluate_live(now);
        break;
      case State::kBackoff:
        if (now >= backoff_until_ns_ && cap_allows(now)) {
          go(State::kRequesting, now);
        }
        break;
    }
  }
  return state_ != before || published_ != before_published;
}

void SessionCore::go(State s, std::int64_t now)
{
  state_ = s;
  state_since_ns_ = now;
  if (s == State::kRequesting) {
    published_ = false;
  }
  if (s == State::kLive) {
    live_since_ns_ = now;
    rio_live_seen_ = false;
    stable_done_ = false;
    ++counters_.lives;
  }
}

void SessionCore::enter_requesting(std::int64_t now)
{
  if (have_backoff_ && now < backoff_until_ns_) {
    go(State::kBackoff, now);  // the back-off is never bypassed (A2)
  } else {
    go(State::kRequesting, now);
  }
}

void SessionCore::abandon_attempt(std::int64_t now)
{
  if (state_ == State::kRequesting || state_ == State::kMatching ||
    state_ == State::kConfirming)
  {
    enter_requesting(now);  // not a failure (A3, A8)
  }
}

int SessionCore::requests_in_window(std::int64_t now) const
{
  int n = 0;
  for (int k = 0; k < request_times_count_; ++k) {
    const int idx = (request_times_head_ + kMaxCapPerMinute - 1 - k) % kMaxCapPerMinute;
    if (now - request_times_[static_cast<std::size_t>(idx)] < kCapWindowNs) {
      ++n;
    }
  }
  return n;
}

bool SessionCore::cap_allows(std::int64_t now) const
{
  return requests_in_window(now) < cfg_.cap_per_minute;
}

bool SessionCore::may_request(std::int64_t now) const
{
  const bool spaced = req_n_ == 0 || now - request_ns_ >= cfg_.t_bo0_ns;
  return spaced && cap_allows(now);
}

void SessionCore::publish_request(std::int64_t now)
{
  ++req_n_;
  orin_sid_ = next_sid();
  published_ = true;
  request_ns_ = now;
  request_times_[static_cast<std::size_t>(request_times_head_)] = now;
  request_times_head_ = (request_times_head_ + 1) % kMaxCapPerMinute;
  if (request_times_count_ < kMaxCapPerMinute) {
    ++request_times_count_;
  }
  ++counters_.starts;
  echo_seen_ = false;
  echo_hb_ = 0;
  if (requests_in_window(now) >= cfg_.cap_per_minute) {
    raise_fault(Fault::kCapReached);
  }
}

void SessionCore::fail(Reason why, std::int64_t now)
{
  ++failures_;
  ++counters_.failures_total;
  last_reason_ = why;
  // min(T_bo0 * 2^(f-1), T_bo_max), doubling only while below the max: no overflow for any f.
  std::int64_t d = cfg_.t_bo0_ns;
  for (std::int64_t i = 1; i < failures_ && d < cfg_.t_bo_max_ns; ++i) {
    d *= 2;
  }
  if (d > cfg_.t_bo_max_ns) {
    d = cfg_.t_bo_max_ns;
  }
  have_backoff_ = true;
  backoff_until_ns_ = now + d;
  go(State::kBackoff, now);
  if (failures_ >= cfg_.fault_failures) {
    raise_fault(Fault::kFailures);
  }
}

void SessionCore::end_live(Reason why, std::int64_t now)
{
  last_reason_ = why;
  if (stable_done_) {
    enter_requesting(now);  // a long session: not a failure
  } else {
    fail(why, now);  // a short session is a failure, whatever ended it
  }
}

void SessionCore::stable_reached()
{
  stable_done_ = true;
  failures_ = 0;
  session_fault_ = Fault::kNone;
  latched_.fill(false);
}

void SessionCore::evaluate_match(std::int64_t now)
{
  if (!answer_same()) {
    fail(Reason::kAnswerChanged, now);
    return;
  }
  const int i = find_seq(start_seq_);
  if (i < 0) {
    if (hist_count_ > 0 && start_seq_ <= newest_seq()) {
      fail(Reason::kTooOld, now);  // evicted or lost: it will never arrive (A6)
    } else if (now - request_ns_ > cfg_.t_req_ns) {
      fail(Reason::kNoAnswer, now);
    }
    return;  // not received yet: wait
  }
  const std::size_t si = static_cast<std::size_t>(i);
  if (hist_bits_[si] != as_u64(start_bits_)) {
    fail(Reason::kBitsMismatch, now);
    return;
  }
  const int p = find_seq(start_seq_ - 1);
  if (p < 0) {
    fail(start_seq_ - 1 < oldest_seq() ? Reason::kTooOld : Reason::kNoGap, now);
    return;
  }
  // RIO time only: the difference of two Spine stamps.
  const double gap = std::bit_cast<double>(hist_bits_[si]) -
    std::bit_cast<double>(hist_bits_[static_cast<std::size_t>(p)]);
  const double need = (static_cast<double>(cfg_.gap_k) + 0.5) * cfg_.trigger_period_s;
  if (gap >= need) {
    go(State::kConfirming, now);
  } else {
    fail(Reason::kNoGap, now);
  }
}

void SessionCore::evaluate_confirm(std::int64_t now)
{
  if (!answer_same()) {
    fail(Reason::kAnswerChanged, now);
    return;
  }
  const bool ours = tav_.matched_orin_sid == orin_sid_ && tav_.matched_session_n == req_n_;
  if (ours) {
    const auto outcome = static_cast<MatchOutcome>(tav_.match_outcome);
    if (outcome == MatchOutcome::kFound) {
      const int i = find_seq(start_seq_);
      if (tav_.matched_start_seq == start_seq_ && i >= 0 &&
        tav_.matched_start_stamp_bits == hist_bits_[static_cast<std::size_t>(i)])
      {
        go(State::kLive, now);
        return;
      }
    } else if (outcome == MatchOutcome::kNotFound) {
      fail(Reason::kNotFound, now);
      return;
    } else if (outcome == MatchOutcome::kNoLock) {
      fail(Reason::kNoLock, now);
      return;
    }
  }
  if (now - state_since_ns_ > cfg_.t_confirm_ns) {
    fail(Reason::kConfirmTimeout, now);
  }
}

void SessionCore::evaluate_live(std::int64_t now)
{
  if (!stable_done_ && now - live_since_ns_ >= cfg_.t_stable_ns) {
    stable_reached();
  }
  if (tav_request_raised_) {
    end_live(Reason::kTavslamRequest, now);
    return;
  }
  if (rio_live_for_start()) {
    rio_live_seen_ = true;
  } else if (rio_live_seen_) {
    end_live(Reason::kSessionDropped, now);
    return;
  } else if (now - live_since_ns_ > cfg_.t_to_ns) {
    end_live(Reason::kRioNotLive, now);
    return;
  }
  const std::int64_t base =
    echo_seen_ && echo_rise_ns_ > live_since_ns_ ? echo_rise_ns_ : live_since_ns_;
  if (now - base > cfg_.t_to_ns) {
    end_live(Reason::kEchoTimeout, now);
  }
}

void SessionCore::raise_fault(Fault f)
{
  const auto idx = static_cast<std::size_t>(f);
  if (!latched_[idx]) {
    latched_[idx] = true;
    session_fault_ = f;
    ++counters_.fault_raises;
  }
}

void SessionCore::update_fault_timers(std::int64_t now)
{
  const bool rio_ok = rio_fresh_at(now);
  const bool tav_ok = tav_ready_at(now);
  if (rio_ok && tav_ok && state_ != State::kLive) {
    if (!ns_timing_) {
      ns_timing_ = true;
      ns_since_ns_ = now;
    } else if (now - ns_since_ns_ >= cfg_.t_fault_ns) {
      raise_fault(Fault::kNoSession);
    }
  } else {
    ns_timing_ = false;
  }
  if (rio_ok && !tav_ok) {
    if (!tnr_timing_) {
      tnr_timing_ = true;
      tnr_since_ns_ = now;
    } else if (now - tnr_since_ns_ >= cfg_.t_fault_ns) {
      raise_fault(Fault::kTavslamNotReady);
    }
  } else {
    tnr_timing_ = false;
  }
}

// ------------------------------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------------------------------
bool SessionCore::rio_fresh_at(std::int64_t now) const
{
  return rio_known_ && rio_rise_seen_ && now - rio_rise_ns_ <= cfg_.t_to_ns;
}

bool SessionCore::tav_ready_at(std::int64_t now) const
{
  return tav_known_ && tav_rise_seen_ && now - tav_rise_ns_ <= cfg_.t_stale_ns && tav_.ready != 0;
}

bool SessionCore::answer_valid() const
{
  return rio_content_valid_ && published_ && rio_.echo_orin_sid == as_i64(orin_sid_) &&
         rio_.ans_n == req_n_ && rio_.start_seq >= 0;
}

bool SessionCore::answer_same() const
{
  return rio_content_valid_ && rio_.echo_orin_sid == as_i64(orin_sid_) &&
         rio_.ans_n == req_n_ && rio_.start_seq == start_seq_ && rio_.start_bits == start_bits_;
}

bool SessionCore::rio_live_for_start() const
{
  return answer_same() && rio_.rio_state == static_cast<std::int64_t>(RioState::kLive);
}

std::int64_t SessionCore::newest_seq() const
{
  return hist_seq_[(hist_head_ + kHistorySize - 1) % kHistorySize];
}

std::int64_t SessionCore::oldest_seq() const
{
  return hist_seq_[(hist_head_ + kHistorySize - hist_count_) % kHistorySize];
}

int SessionCore::find_seq(std::int64_t seq) const
{
  if (hist_count_ == 0 || seq < oldest_seq() || seq > newest_seq()) {
    return -1;
  }
  for (std::size_t k = 0; k < hist_count_; ++k) {
    const std::size_t idx = (hist_head_ + kHistorySize - 1 - k) % kHistorySize;
    if (hist_seq_[idx] == seq) {
      return static_cast<int>(idx);
    }
  }
  return -1;
}

std::uint64_t SessionCore::next_sid()
{
  // splitmix64; nonzero and different from the current id.
  for (;;) {
    rng_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = rng_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    z ^= z >> 31;
    if (z != 0 && z != orin_sid_) {
      return z;
    }
  }
}

GateVerdict SessionCore::gate_pose(double controller_timestamp) const
{
  if (state_ != State::kLive) {
    return GateVerdict::kNotLive;
  }
  const std::uint64_t bits = std::bit_cast<std::uint64_t>(controller_timestamp);
  bool before = false;
  for (std::size_t k = 0; k < hist_count_; ++k) {
    const std::size_t idx = (hist_head_ + kHistorySize - 1 - k) % kHistorySize;
    if (hist_bits_[idx] == bits) {
      if (hist_seq_[idx] >= start_seq_) {
        return GateVerdict::kPass;
      }
      before = true;
    }
  }
  return before ? GateVerdict::kBeforeStart : GateVerdict::kNotInTable;
}

void SessionCore::count_gate(GateVerdict v)
{
  switch (v) {
    case GateVerdict::kPass:
      ++counters_.gate_pass;
      break;
    case GateVerdict::kNotLive:
      ++counters_.gate_not_live;
      break;
    case GateVerdict::kNotInTable:
      ++counters_.gate_not_in_table;
      break;
    case GateVerdict::kBeforeStart:
      ++counters_.gate_before_start;
      break;
  }
}

bool SessionCore::take_changed()
{
  const bool c = changed_;
  changed_ = false;
  return c;
}

void SessionCore::rebuild_rows()
{
  const bool live = state_ == State::kLive;
  const bool standing = (state_ == State::kRequesting && published_) ||
    state_ == State::kMatching || state_ == State::kConfirming || live;
  const bool pending = state_ == State::kConfirming || live;
  const Fault f = fault();

  OrinRow o;
  o.orin_sid = as_i64(orin_sid_);
  o.hb = hb_;
  o.state = static_cast<std::int64_t>(state_);
  o.req_n = standing ? req_n_ : 0;
  o.echo_rio_sid = rio_known_ ? rio_sid_ : 0;
  o.echo_rio_hb = rio_known_ ? rio_hb_ : 0;
  o.tavslam_instance = as_i64(tav_instance_);
  o.tavslam_cam_mask = tav_known_ ?
    static_cast<std::int64_t>(tav_.ready_cam_mask) |
    (static_cast<std::int64_t>(tav_.locked_cam_mask) << 8) : 0;
  o.live_start_seq = live ? start_seq_ : -1;
  o.live_start_bits = live ? start_bits_ : 0;
  o.failures = failures_;
  o.last_reason = static_cast<std::int64_t>(last_reason_);
  o.fault = static_cast<std::int64_t>(f);
  const OrinRowArray oa = o.encode();

  SpineSessionRow s;
  s.state = static_cast<std::uint32_t>(state_);
  s.node_instance = node_instance_;
  s.counter = spine_row_.counter;
  s.orin_sid = orin_sid_;
  s.rio_sid = rio_known_ ? as_u64(rio_sid_) : 0;
  s.session_n = pending ? req_n_ : 0;
  s.start_seq = pending ? start_seq_ : -1;
  s.start_stamp_bits = pending ? as_u64(start_bits_) : 0;
  s.for_tavslam_instance = tav_instance_;
  s.echo_tavslam_counter = tav_counter_;
  s.live = live ? 1 : 0;
  s.pause_k = static_cast<std::uint8_t>(cfg_.gap_k);
  s.fault = static_cast<std::uint32_t>(f);

  if (oa != orin_row_ || !(s == spine_row_)) {
    s.counter = spine_row_.counter + 1;  // A12
    orin_row_ = oa;
    spine_row_ = s;
    changed_ = true;
  }
}

}  // namespace spine::session
