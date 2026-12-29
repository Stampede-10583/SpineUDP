// Session handshake core: the Spine node's state machine (docs/session-handshake.md sections 3-7).
// ROS-free, no clock, no allocation after construction, no exceptions, no locks (the companion
// serialises every call with its own mutex), fixed-size arrays only.
//
// Time: every entry point that needs time takes now_ns, the Orin MONOTONIC clock in ns, read by
// the caller. It is used ONLY for liveness timers (heartbeat freshness, T_req, T_confirm,
// back-off, faults; Aiden 2026-12-08 and D3 2026-12-13). All data time is RIO time: trigger
// stamps are held as their exact 64 bits and the only arithmetic on them is the gap check
// ts(S) - ts(S-1), a difference of two RIO stamps.
//
// Inputs, in any order: on_rio_row (every NT value of /Spine/Session/rio), on_rio_absent (NT
// disconnected or the topic unpublished), on_tavslam_status (every row from /tavslam.session),
// on_trigger (each new Stream 3 trigger, oldest first), on_stream3_restart, set_ring_fault and
// advance (call at least every few ms; drives the heartbeat grid and the timers).
// Outputs: orin_row() for NT, spine_row() for /spine.session, take_changed() to publish at once,
// gate_pose() for the Stream 2 sender (design section 7 layer 2).
//
// Readings of the design chosen where it was ambiguous (safe reading: nothing blocks driving,
// nothing goes LIVE without TavSLAM's FOUND and the RIO's echo):
//  A1 A new rio_sid (or tavslam_instance) is a restart of that side and is counted. Its first row
//     only seeds the heartbeat, so the side is not fresh until a second row with a higher hb
//     (counter). The node therefore passes through WAIT_RIO (NOT_READY) until then, and then goes
//     to REQUESTING with a new n: never to REQUESTING on a row nobody has seen rise.
//  A2 The back-off deadline is never bypassed: a restart, a stale side or a return from NOT_READY
//     that would enter REQUESTING goes to BACKOFF instead while the deadline is pending (the design
//     table says "REQUESTING" for a restart during BACKOFF; the min spacing and cap alone would let
//     a crash-looping peer cut the back-off short).
//  A3 A session that ends from LIVE for any reason, including a stale side, follows the T_stable
//     rule (short = a failure and a back-off deadline). Then the stale rules pick the state
//     (NOT_READY / WAIT_RIO), and A2 keeps the deadline. Outside LIVE a stale side or a restart
//     abandons the attempt without a failure.
//  A4 "LIVE lasted T_stable" is judged only by advance()/events that observe it: if a session ends
//     on a forward clock jump without T_stable ever having been observed, it is a short session.
//  A5 A RIO row with the same hb as the last one does not refresh freshness, but its content is
//     taken (the RIO publishes a changed row at once, between its hb ticks). A row with a lower hb
//     from the same rio_sid is ignored. A TavSLAM row with the same counter is ignored completely;
//     a LOWER counter under the same instance id is a TavSLAM restart (an id reused by a fixed
//     seed: hardware check 2026-12-14). Rows with rio_sid == 0 or tavslam_instance == 0 are
//     ignored (0 = none).
//  A6 MATCHING: S newer than every trigger seen is waited for until T_req from the request, then
//     fail(NO_ANSWER). S at or below the newest seen but not in the history (evicted, or lost in a
//     Stream 3 gap) -> fail(TOO_OLD). S present but S-1 older than the history -> TOO_OLD; S-1
//     missing inside the history (lost) -> NO_GAP (the gap can't be verified).
//  A7 CONFIRMING: an outcome counts only if matched_orin_sid and matched_session_n are ours.
//     NOT_FOUND / NO_LOCK for another start are ignored (as FOUND for another start is). FOUND for
//     our (sid, n) but another S or other bits is ignored too, so it ends as CONFIRM_TIMEOUT.
//  A8 A Stream 3 restart clears the history; in MATCHING or CONFIRMING it abandons the attempt
//     (back to REQUESTING, no failure); in LIVE it ends the session (STREAM3_RESTART).
//  A9 TavSLAM raising request_n is acted on only in LIVE; outside LIVE the node is already
//     starting.
//  A10 last_reason is set by every failure and by every end of a LIVE session (also a long one).
//  A11 Faults are latched per code; fault() reports the most recently raised session fault, else
//     the ring fault. kCapReached is raised when a request brings the last-60-s count to the cap.
//     All session faults clear together after T_stable of LIVE.
//  A12 Spine row counter: +1 on every change of either row's content (including each hb tick), so
//     two different rows never share a counter. session_n / start_seq / start_stamp are set only in
//     CONFIRMING and LIVE (the "pending start", section 11); otherwise 0 / -1 / 0.
//  A13 NT req_n shows n only while the request stands (REQUESTING after it was published, MATCHING,
//     CONFIRMING, LIVE), else 0. live_start_seq / live_start_bits are set only in LIVE.
//  A14 An invalid Config is replaced by the defaults (no exceptions); config_valid() says so.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "spine_link/session_rows.hpp"

namespace spine::session
{

inline constexpr int kMaxCapPerMinute = 16;
inline constexpr std::int64_t kCapWindowNs = 60'000'000'000;
inline constexpr std::size_t kHistorySize = 256;
inline constexpr std::int64_t kMaxDurationNs = 3'600'000'000'000;  // 1 h; keeps the math in int64

// All timers PLACEHOLDER except where Aiden set them (T_hb, T_to, T_confirm, back-off).
struct Config
{
  std::int64_t t_hb_ns = 100'000'000;
  std::int64_t t_to_ns = 500'000'000;
  std::int64_t t_stale_ns = 500'000'000;
  std::int64_t t_req_ns = 2'000'000'000;
  std::int64_t t_confirm_ns = 1'000'000'000;
  std::int64_t t_bo0_ns = 1'000'000'000;
  std::int64_t t_bo_max_ns = 10'000'000'000;
  std::int64_t t_stable_ns = 10'000'000'000;
  std::int64_t t_fault_ns = 10'000'000'000;
  int cap_per_minute = 6;  // 1..kMaxCapPerMinute
  int fault_failures = 3;
  int gap_k = 2;  // 1..255 (pause_k is a u8)
  double trigger_period_s = 1.0 / 60.0;

  // Every duration in (0, 1 h]; t_hb < t_to < t_stable; t_bo0 <= t_bo_max; cap 1..16;
  // fault_failures >= 1; gap_k 1..255; trigger_period_s finite and > 0.
  bool valid() const;
};

enum class GateVerdict : std::uint8_t
{
  kPass = 0,
  kNotLive = 1,
  kNotInTable = 2,
  kBeforeStart = 3,
};

struct Counters
{
  std::int64_t starts = 0;          // requests published
  std::int64_t lives = 0;           // entries into LIVE
  std::int64_t failures_total = 0;  // every fail(), never reset
  std::int64_t gate_pass = 0;
  std::int64_t gate_not_live = 0;
  std::int64_t gate_not_in_table = 0;
  std::int64_t gate_before_start = 0;
  std::int64_t clock_backwards = 0;
  std::int64_t rio_restarts = 0;
  std::int64_t tavslam_restarts = 0;
  std::int64_t fault_raises = 0;
  std::int64_t rows_ignored = 0;    // rio_sid 0, tavslam_instance 0, lower hb
};

class SessionCore
{
public:
  SessionCore(const Config & cfg, std::uint64_t rng_seed, std::uint64_t node_instance);

  void on_rio_row(const RioRow & row, std::int64_t now_ns);
  void on_rio_absent(std::int64_t now_ns);
  void on_tavslam_status(const TavslamStatusRow & row, std::int64_t now_ns);
  void on_trigger(std::int64_t trigger_seq, double ts);  // seq <= the newest seen is ignored
  void on_stream3_restart(std::int64_t now_ns);
  void set_ring_fault(Fault f);
  void advance(std::int64_t now_ns);

  // Layer 2 gate: kPass only if LIVE and the bits of ts equal a history entry with seq >= S.
  // A fault never closes the gate by itself.
  GateVerdict gate_pose(double controller_timestamp) const;
  void count_gate(GateVerdict v);

  State state() const {return state_;}
  Fault fault() const {return session_fault_ != Fault::kNone ? session_fault_ : ring_fault_;}
  Fault session_fault() const {return session_fault_;}
  Fault ring_fault() const {return ring_fault_;}
  Reason last_reason() const {return last_reason_;}
  std::int64_t failures() const {return failures_;}
  std::int64_t request_n() const {return req_n_;}  // number of the last request drawn (0 = none)
  std::uint64_t orin_sid() const {return orin_sid_;}
  std::int64_t hb() const {return hb_;}
  std::int64_t live_start_seq() const {return state_ == State::kLive ? start_seq_ : -1;}
  std::int64_t backoff_until_ns() const {return backoff_until_ns_;}
  bool rio_fresh() const {return rio_fresh_at(last_now_);}
  bool tavslam_ready() const {return tav_ready_at(last_now_);}
  bool config_valid() const {return config_valid_;}
  const Config & config() const {return cfg_;}
  const OrinRowArray & orin_row() const {return orin_row_;}
  const SpineSessionRow & spine_row() const {return spine_row_;}
  const Counters & counters() const {return counters_;}
  bool take_changed();

private:
  std::int64_t clamp_now(std::int64_t now_ns);
  void settle(std::int64_t now);
  bool step_once(std::int64_t now);
  void go(State s, std::int64_t now);
  void enter_requesting(std::int64_t now);
  bool cap_allows(std::int64_t now) const;
  int requests_in_window(std::int64_t now) const;
  bool may_request(std::int64_t now) const;
  void publish_request(std::int64_t now);
  void fail(Reason why, std::int64_t now);
  void end_live(Reason why, std::int64_t now);
  void abandon_attempt(std::int64_t now);
  void raise_fault(Fault f);
  void update_fault_timers(std::int64_t now);
  void stable_reached();
  void evaluate_match(std::int64_t now);
  void evaluate_confirm(std::int64_t now);
  void evaluate_live(std::int64_t now);
  bool rio_fresh_at(std::int64_t now) const;
  bool tav_ready_at(std::int64_t now) const;
  bool answer_valid() const;
  bool answer_same() const;
  bool rio_live_for_start() const;
  int find_seq(std::int64_t seq) const;
  std::int64_t oldest_seq() const;
  std::int64_t newest_seq() const;
  std::uint64_t next_sid();
  void rebuild_rows();

  Config cfg_;
  bool config_valid_;
  std::uint64_t rng_;
  std::uint64_t node_instance_;

  bool have_now_ = false;
  std::int64_t last_now_ = 0;

  bool hb_started_ = false;
  std::int64_t hb_ = 0;
  std::int64_t hb_next_ns_ = 0;

  State state_ = State::kNotReady;
  std::int64_t state_since_ns_ = 0;

  // RIO side.
  bool rio_known_ = false;
  bool rio_rise_seen_ = false;
  bool rio_content_valid_ = false;
  std::int64_t rio_sid_ = 0;
  std::int64_t rio_hb_ = 0;
  std::int64_t rio_rise_ns_ = 0;
  RioRow rio_{};

  // TavSLAM side.
  bool tav_known_ = false;
  bool tav_rise_seen_ = false;
  bool tav_request_raised_ = false;
  std::uint64_t tav_instance_ = 0;
  std::uint64_t tav_counter_ = 0;
  std::int64_t tav_rise_ns_ = 0;
  std::int64_t tav_request_n_ = 0;
  TavslamStatusRow tav_{};

  // Request and answer.
  bool published_ = false;
  std::int64_t req_n_ = 0;
  std::uint64_t orin_sid_ = 0;
  std::int64_t request_ns_ = 0;
  std::array<std::int64_t, kMaxCapPerMinute> request_times_{};
  int request_times_count_ = 0;
  int request_times_head_ = 0;
  std::int64_t start_seq_ = -1;
  std::int64_t start_bits_ = 0;

  // Echo of our heartbeat (per orin_sid).
  std::int64_t echo_hb_ = 0;
  std::int64_t echo_rise_ns_ = 0;
  bool echo_seen_ = false;

  // LIVE.
  std::int64_t live_since_ns_ = 0;
  bool rio_live_seen_ = false;
  bool stable_done_ = false;

  // Back-off and failures.
  bool have_backoff_ = false;
  std::int64_t backoff_until_ns_ = 0;
  std::int64_t failures_ = 0;
  Reason last_reason_ = Reason::kNone;

  // Faults.
  Fault session_fault_ = Fault::kNone;
  Fault ring_fault_ = Fault::kNone;
  std::array<bool, 5> latched_{};  // indexed by the session fault code 1..4
  bool ns_timing_ = false;
  std::int64_t ns_since_ns_ = 0;
  bool tnr_timing_ = false;
  std::int64_t tnr_since_ns_ = 0;

  // Trigger history: ring of (seq, ts bits), seqs strictly increasing.
  std::array<std::int64_t, kHistorySize> hist_seq_{};
  std::array<std::uint64_t, kHistorySize> hist_bits_{};
  std::size_t hist_head_ = 0;   // next write index
  std::size_t hist_count_ = 0;

  OrinRowArray orin_row_{};
  SpineSessionRow spine_row_{};
  bool changed_ = false;

  Counters counters_{};
};

}  // namespace spine::session
