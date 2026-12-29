// Session handshake rows (docs/session-handshake.md sections 9 and 11). Header-only, ROS-free.
//
//   - The two NetworkTables int[] rows: /Spine/Session/orin (written by the Spine node, 14 int64)
//     and /Spine/Session/rio (written by the robot program, 13 int64). Index constants are the
//     section 9 table; keep them in lockstep with SessionRows in SpineUDP.java.
//   - The two shared-memory rows exchanged with TavSLAM: SpineSessionRow (node -> TavSLAM, 88 B)
//     and TavslamStatusRow (TavSLAM -> node, 72 B). Explicit little-endian byte layout at constexpr
//     offsets, never a struct cast. Layout confirmed by TavSLAM (2026-12-13).
//
// Rules this file holds to (same as protocol.hpp):
//   - Every field is loaded and stored byte by byte at its absolute offset, little-endian.
//   - A float64 that carries RIO time (start_stamp, matched_start_stamp) is held as its raw 64 bits
//     (std::uint64_t) and copied verbatim, so NaN payloads and -0.0 survive. No arithmetic.
//   - Padding bytes (2..3 and 82..83 of SpineSessionRow, 2..7 of TavslamStatusRow) are written
//     as zero and ignored on read.
//   - decode rejects a wrong row_version or a buffer shorter than the row; a longer buffer is
//     accepted (the extra bytes are ignored).
#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "spine_link/protocol.hpp"

namespace spine::session
{

// ------------------------------------------------------------------------------------------
// Codes shared by the core and the rows. Explicit values: they are on the wire (NT int64 and the
// shm u32 fields) and mirrored in Java.
// ------------------------------------------------------------------------------------------
enum class State : std::int64_t
{
  kNotReady = 0,
  kWaitRio = 1,
  kRequesting = 2,
  kMatching = 3,
  kConfirming = 4,
  kLive = 5,
  kBackoff = 6,
};

enum class RioState : std::int64_t
{
  kWaitOrin = 0,
  kGapPending = 1,
  kAnswered = 2,
  kLive = 3,
  kLost = 4,
};

enum class Reason : std::int64_t
{
  kNone = 0,
  kNoAnswer = 1,
  kBitsMismatch = 2,
  kNoGap = 3,
  kTooOld = 4,
  kAnswerChanged = 5,
  kNotFound = 6,
  kNoLock = 7,
  kConfirmTimeout = 8,
  kRioNotLive = 9,
  kSessionDropped = 10,
  kEchoTimeout = 11,
  kTavslamRequest = 12,
  kStream3Restart = 13,
  kRioRestart = 14,
  kTavslamRestart = 15,
  kRioStale = 16,
  kTavslamStale = 17,
};

enum class Fault : std::int64_t
{
  kNone = 0,
  kFailures = 1,
  kNoSession = 2,
  kCapReached = 3,
  kTavslamNotReady = 4,
  kRingFull = 10,
  kRingStaleConsumer = 11,
  kRingVersion = 12,
  kRingStaleProducer = 13,
};

// TavslamStatusRow.match_outcome values. Any other value is treated as pending.
enum class MatchOutcome : std::uint8_t
{
  kPending = 0,
  kFound = 1,
  kNotFound = 2,
  kNoLock = 3,
};

// TavslamStatusRow.request_reason: codes 0-4 are TavSLAM's own (the companion logs each rise of
// request_n with its reason). 5 is
// the one the reference consumer raises itself: a ring resync or reopen lost data between the node
// and TavSLAM.
inline constexpr std::uint32_t kRequestReasonRingResync = 5;

// ------------------------------------------------------------------------------------------
// NetworkTables rows (section 9), int64 arrays
// ------------------------------------------------------------------------------------------
inline constexpr std::int64_t kNtRowVersion = 1;

namespace orin_idx
{
inline constexpr std::size_t kVersion = 0;
inline constexpr std::size_t kOrinSid = 1;
inline constexpr std::size_t kHb = 2;
inline constexpr std::size_t kState = 3;
inline constexpr std::size_t kReqN = 4;
inline constexpr std::size_t kEchoRioSid = 5;
inline constexpr std::size_t kEchoRioHb = 6;
inline constexpr std::size_t kTavslamInstance = 7;
inline constexpr std::size_t kTavslamCamMask = 8;
inline constexpr std::size_t kLiveStartSeq = 9;
inline constexpr std::size_t kLiveStartBits = 10;
inline constexpr std::size_t kFailures = 11;
inline constexpr std::size_t kLastReason = 12;
inline constexpr std::size_t kFault = 13;
inline constexpr std::size_t kLen = 14;
}  // namespace orin_idx

namespace rio_idx
{
inline constexpr std::size_t kVersion = 0;
inline constexpr std::size_t kRioSid = 1;
inline constexpr std::size_t kHb = 2;
inline constexpr std::size_t kRioState = 3;
inline constexpr std::size_t kEchoOrinSid = 4;
inline constexpr std::size_t kEchoOrinHb = 5;
inline constexpr std::size_t kAnsN = 6;
inline constexpr std::size_t kStartSeq = 7;
inline constexpr std::size_t kStartBits = 8;
inline constexpr std::size_t kGapK = 9;
inline constexpr std::size_t kAnswersLastMinute = 10;
inline constexpr std::size_t kFault = 11;
inline constexpr std::size_t kEnabled = 12;
inline constexpr std::size_t kLen = 13;
}  // namespace rio_idx

using OrinRowArray = std::array<std::int64_t, orin_idx::kLen>;
using RioRowArray = std::array<std::int64_t, rio_idx::kLen>;

// /Spine/Session/orin. Ids are random 64-bit values carried as their int64 bit pattern.
// tavslam_cam_mask packs TavSLAM's ready_cam_mask in bits 0-7 and locked_cam_mask in bits 8-15
// (section 9 names one mask; this carries both, losslessly).
struct OrinRow
{
  std::int64_t orin_sid = 0;
  std::int64_t hb = 0;
  std::int64_t state = 0;
  std::int64_t req_n = 0;
  std::int64_t echo_rio_sid = 0;
  std::int64_t echo_rio_hb = 0;
  std::int64_t tavslam_instance = 0;
  std::int64_t tavslam_cam_mask = 0;
  std::int64_t live_start_seq = -1;
  std::int64_t live_start_bits = 0;
  std::int64_t failures = 0;
  std::int64_t last_reason = 0;
  std::int64_t fault = 0;

  bool operator==(const OrinRow &) const = default;

  OrinRowArray encode() const
  {
    OrinRowArray a{};
    a[orin_idx::kVersion] = kNtRowVersion;
    a[orin_idx::kOrinSid] = orin_sid;
    a[orin_idx::kHb] = hb;
    a[orin_idx::kState] = state;
    a[orin_idx::kReqN] = req_n;
    a[orin_idx::kEchoRioSid] = echo_rio_sid;
    a[orin_idx::kEchoRioHb] = echo_rio_hb;
    a[orin_idx::kTavslamInstance] = tavslam_instance;
    a[orin_idx::kTavslamCamMask] = tavslam_cam_mask;
    a[orin_idx::kLiveStartSeq] = live_start_seq;
    a[orin_idx::kLiveStartBits] = live_start_bits;
    a[orin_idx::kFailures] = failures;
    a[orin_idx::kLastReason] = last_reason;
    a[orin_idx::kFault] = fault;
    return a;
  }

  // Rejects a null pointer, version != 1 or fewer than 14 values (for the fake RIO and tests).
  static std::optional<OrinRow> parse(const std::int64_t * v, std::size_t len)
  {
    if (v == nullptr || len < orin_idx::kLen || v[orin_idx::kVersion] != kNtRowVersion) {
      return std::nullopt;
    }
    OrinRow r;
    r.orin_sid = v[orin_idx::kOrinSid];
    r.hb = v[orin_idx::kHb];
    r.state = v[orin_idx::kState];
    r.req_n = v[orin_idx::kReqN];
    r.echo_rio_sid = v[orin_idx::kEchoRioSid];
    r.echo_rio_hb = v[orin_idx::kEchoRioHb];
    r.tavslam_instance = v[orin_idx::kTavslamInstance];
    r.tavslam_cam_mask = v[orin_idx::kTavslamCamMask];
    r.live_start_seq = v[orin_idx::kLiveStartSeq];
    r.live_start_bits = v[orin_idx::kLiveStartBits];
    r.failures = v[orin_idx::kFailures];
    r.last_reason = v[orin_idx::kLastReason];
    r.fault = v[orin_idx::kFault];
    return r;
  }
};

// /Spine/Session/rio.
struct RioRow
{
  std::int64_t rio_sid = 0;
  std::int64_t hb = 0;
  std::int64_t rio_state = 0;
  std::int64_t echo_orin_sid = 0;
  std::int64_t echo_orin_hb = 0;
  std::int64_t ans_n = 0;
  std::int64_t start_seq = -1;
  std::int64_t start_bits = 0;
  std::int64_t gap_k = 0;
  std::int64_t answers_last_minute = 0;
  std::int64_t fault = 0;
  std::int64_t enabled = 0;  // information only; never read by any gate

  bool operator==(const RioRow &) const = default;

  // Rejects a null pointer, version != 1 or fewer than 13 values. Extra values are ignored.
  static std::optional<RioRow> parse(const std::int64_t * v, std::size_t len)
  {
    if (v == nullptr || len < rio_idx::kLen || v[rio_idx::kVersion] != kNtRowVersion) {
      return std::nullopt;
    }
    RioRow r;
    r.rio_sid = v[rio_idx::kRioSid];
    r.hb = v[rio_idx::kHb];
    r.rio_state = v[rio_idx::kRioState];
    r.echo_orin_sid = v[rio_idx::kEchoOrinSid];
    r.echo_orin_hb = v[rio_idx::kEchoOrinHb];
    r.ans_n = v[rio_idx::kAnsN];
    r.start_seq = v[rio_idx::kStartSeq];
    r.start_bits = v[rio_idx::kStartBits];
    r.gap_k = v[rio_idx::kGapK];
    r.answers_last_minute = v[rio_idx::kAnswersLastMinute];
    r.fault = v[rio_idx::kFault];
    r.enabled = v[rio_idx::kEnabled];
    return r;
  }

  RioRowArray encode() const
  {
    RioRowArray a{};
    a[rio_idx::kVersion] = kNtRowVersion;
    a[rio_idx::kRioSid] = rio_sid;
    a[rio_idx::kHb] = hb;
    a[rio_idx::kRioState] = rio_state;
    a[rio_idx::kEchoOrinSid] = echo_orin_sid;
    a[rio_idx::kEchoOrinHb] = echo_orin_hb;
    a[rio_idx::kAnsN] = ans_n;
    a[rio_idx::kStartSeq] = start_seq;
    a[rio_idx::kStartBits] = start_bits;
    a[rio_idx::kGapK] = gap_k;
    a[rio_idx::kAnswersLastMinute] = answers_last_minute;
    a[rio_idx::kFault] = fault;
    a[rio_idx::kEnabled] = enabled;
    return a;
  }
};

// ------------------------------------------------------------------------------------------
// Shared-memory rows (section 11)
// ------------------------------------------------------------------------------------------
inline constexpr std::uint16_t kShmRowVersion = 1;

namespace detail
{
inline void store_le_u16(std::uint8_t * p, std::uint16_t v)
{
  p[0] = static_cast<std::uint8_t>(v);
  p[1] = static_cast<std::uint8_t>(v >> 8);
}
inline std::uint16_t load_le_u16(const std::uint8_t * p)
{
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}
inline void store_le_u32(std::uint8_t * p, std::uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    p[i] = static_cast<std::uint8_t>(v >> (8 * i));
  }
}
inline std::uint32_t load_le_u32(const std::uint8_t * p)
{
  std::uint32_t v = 0;
  for (int i = 3; i >= 0; --i) {
    v = (v << 8) | p[i];
  }
  return v;
}
}  // namespace detail

// SpineSessionRow (node -> TavSLAM), 88 bytes.
inline constexpr std::size_t kSpineRowSize = 88;
inline constexpr std::size_t kSrOffVersion = 0;        // u16 = 1
inline constexpr std::size_t kSrOffPad0 = 2;           // u16 zero (bytes 2..3)
inline constexpr std::size_t kSrOffState = 4;          // u32 (State)
inline constexpr std::size_t kSrOffNodeInstance = 8;   // u64
inline constexpr std::size_t kSrOffCounter = 16;       // u64
inline constexpr std::size_t kSrOffOrinSid = 24;       // u64
inline constexpr std::size_t kSrOffRioSid = 32;        // u64
inline constexpr std::size_t kSrOffSessionN = 40;      // i64
inline constexpr std::size_t kSrOffStartSeq = 48;      // i64 (-1 none)
inline constexpr std::size_t kSrOffStartStamp = 56;    // f64, bits verbatim
inline constexpr std::size_t kSrOffForTavslam = 64;    // u64
inline constexpr std::size_t kSrOffEchoTavCounter = 72;  // u64
inline constexpr std::size_t kSrOffLive = 80;          // u8
inline constexpr std::size_t kSrOffPauseK = 81;        // u8
inline constexpr std::size_t kSrOffPad1 = 82;          // u16 zero
inline constexpr std::size_t kSrOffFault = 84;         // u32 (Fault)
static_assert(kSrOffFault + 4 == kSpineRowSize);
static_assert(kSrOffPad1 + 2 == kSrOffFault && kSrOffPauseK + 1 == kSrOffPad1);
static_assert(kSrOffEchoTavCounter + 8 == kSrOffLive && kSrOffStartStamp + 8 == kSrOffForTavslam);

// Note on padding: section B1 of the build spec lists "2 u16 0 | 4 u32 state", so the padding of
// SpineSessionRow is bytes 2..3 and the state lives at 4..7. The lead's 2026-12-13 note ("bytes
// 2-7 of both rows") is exact for TavslamStatusRow; for this row bytes 4..7 are the state field.
struct SpineSessionRow
{
  std::uint32_t state = 0;
  std::uint64_t node_instance = 0;
  std::uint64_t counter = 0;
  std::uint64_t orin_sid = 0;
  std::uint64_t rio_sid = 0;
  std::int64_t session_n = 0;
  std::int64_t start_seq = -1;
  std::uint64_t start_stamp_bits = 0;  // the float64 stamp of S, raw bits
  std::uint64_t for_tavslam_instance = 0;
  std::uint64_t echo_tavslam_counter = 0;
  std::uint8_t live = 0;
  std::uint8_t pause_k = 0;
  std::uint32_t fault = 0;

  bool operator==(const SpineSessionRow &) const = default;
};

// Writes all 88 bytes (padding as zero). Returns false and writes nothing if cap < 88.
inline bool encode_spine_session_row(const SpineSessionRow & r, std::uint8_t * d, std::size_t cap)
{
  if (d == nullptr || cap < kSpineRowSize) {
    return false;
  }
  using protocol::store_le_i64;
  using protocol::store_le_u64;
  detail::store_le_u16(d + kSrOffVersion, kShmRowVersion);
  detail::store_le_u16(d + kSrOffPad0, 0);
  detail::store_le_u32(d + kSrOffState, r.state);
  store_le_u64(d + kSrOffNodeInstance, r.node_instance);
  store_le_u64(d + kSrOffCounter, r.counter);
  store_le_u64(d + kSrOffOrinSid, r.orin_sid);
  store_le_u64(d + kSrOffRioSid, r.rio_sid);
  store_le_i64(d + kSrOffSessionN, r.session_n);
  store_le_i64(d + kSrOffStartSeq, r.start_seq);
  store_le_u64(d + kSrOffStartStamp, r.start_stamp_bits);
  store_le_u64(d + kSrOffForTavslam, r.for_tavslam_instance);
  store_le_u64(d + kSrOffEchoTavCounter, r.echo_tavslam_counter);
  d[kSrOffLive] = r.live;
  d[kSrOffPauseK] = r.pause_k;
  detail::store_le_u16(d + kSrOffPad1, 0);
  detail::store_le_u32(d + kSrOffFault, r.fault);
  return true;
}

inline std::optional<SpineSessionRow> decode_spine_session_row(const std::uint8_t * d, std::size_t len)
{
  if (d == nullptr || len < kSpineRowSize || detail::load_le_u16(d + kSrOffVersion) != kShmRowVersion) {
    return std::nullopt;
  }
  using protocol::load_le_i64;
  using protocol::load_le_u64;
  SpineSessionRow r;
  r.state = detail::load_le_u32(d + kSrOffState);
  r.node_instance = load_le_u64(d + kSrOffNodeInstance);
  r.counter = load_le_u64(d + kSrOffCounter);
  r.orin_sid = load_le_u64(d + kSrOffOrinSid);
  r.rio_sid = load_le_u64(d + kSrOffRioSid);
  r.session_n = load_le_i64(d + kSrOffSessionN);
  r.start_seq = load_le_i64(d + kSrOffStartSeq);
  r.start_stamp_bits = load_le_u64(d + kSrOffStartStamp);
  r.for_tavslam_instance = load_le_u64(d + kSrOffForTavslam);
  r.echo_tavslam_counter = load_le_u64(d + kSrOffEchoTavCounter);
  r.live = d[kSrOffLive];
  r.pause_k = d[kSrOffPauseK];
  r.fault = detail::load_le_u32(d + kSrOffFault);
  return r;
}

// TavslamStatusRow (TavSLAM -> node), 72 bytes.
inline constexpr std::size_t kTavRowSize = 72;
inline constexpr std::size_t kTsOffVersion = 0;          // u16 = 1
inline constexpr std::size_t kTsOffPad0 = 2;             // u16 zero
inline constexpr std::size_t kTsOffPad1 = 4;             // u32 zero
inline constexpr std::size_t kTsOffInstance = 8;         // u64
inline constexpr std::size_t kTsOffCounter = 16;         // u64
inline constexpr std::size_t kTsOffReady = 24;           // u8
inline constexpr std::size_t kTsOffReadyCamMask = 25;    // u8
inline constexpr std::size_t kTsOffLockedCamMask = 26;   // u8
inline constexpr std::size_t kTsOffMatchOutcome = 27;    // u8 (MatchOutcome)
inline constexpr std::size_t kTsOffRequestReason = 28;   // u32
inline constexpr std::size_t kTsOffRequestN = 32;        // i64
inline constexpr std::size_t kTsOffMatchedSessionN = 40;  // i64
inline constexpr std::size_t kTsOffMatchedOrinSid = 48;  // u64
inline constexpr std::size_t kTsOffMatchedStartSeq = 56;  // i64
inline constexpr std::size_t kTsOffMatchedStartStamp = 64;  // f64, bits verbatim
static_assert(kTsOffMatchedStartStamp + 8 == kTavRowSize);
static_assert(kTsOffRequestReason + 4 == kTsOffRequestN && kTsOffPad1 + 4 == kTsOffInstance);

struct TavslamStatusRow
{
  std::uint64_t tavslam_instance = 0;
  std::uint64_t counter = 0;
  std::uint8_t ready = 0;
  std::uint8_t ready_cam_mask = 0;
  std::uint8_t locked_cam_mask = 0;
  std::uint8_t match_outcome = 0;  // MatchOutcome, raw
  std::uint32_t request_reason = 0;
  std::int64_t request_n = 0;
  std::int64_t matched_session_n = 0;
  std::uint64_t matched_orin_sid = 0;
  std::int64_t matched_start_seq = -1;
  std::uint64_t matched_start_stamp_bits = 0;  // from TavSLAM's own trigger table, raw bits

  bool operator==(const TavslamStatusRow &) const = default;
};

// Writes all 72 bytes (padding as zero). Returns false and writes nothing if cap < 72.
inline bool encode_tavslam_status_row(const TavslamStatusRow & r, std::uint8_t * d, std::size_t cap)
{
  if (d == nullptr || cap < kTavRowSize) {
    return false;
  }
  using protocol::store_le_i64;
  using protocol::store_le_u64;
  detail::store_le_u16(d + kTsOffVersion, kShmRowVersion);
  detail::store_le_u16(d + kTsOffPad0, 0);
  detail::store_le_u32(d + kTsOffPad1, 0);
  store_le_u64(d + kTsOffInstance, r.tavslam_instance);
  store_le_u64(d + kTsOffCounter, r.counter);
  d[kTsOffReady] = r.ready;
  d[kTsOffReadyCamMask] = r.ready_cam_mask;
  d[kTsOffLockedCamMask] = r.locked_cam_mask;
  d[kTsOffMatchOutcome] = r.match_outcome;
  detail::store_le_u32(d + kTsOffRequestReason, r.request_reason);
  store_le_i64(d + kTsOffRequestN, r.request_n);
  store_le_i64(d + kTsOffMatchedSessionN, r.matched_session_n);
  store_le_u64(d + kTsOffMatchedOrinSid, r.matched_orin_sid);
  store_le_i64(d + kTsOffMatchedStartSeq, r.matched_start_seq);
  store_le_u64(d + kTsOffMatchedStartStamp, r.matched_start_stamp_bits);
  return true;
}

inline std::optional<TavslamStatusRow> decode_tavslam_status_row(const std::uint8_t * d, std::size_t len)
{
  if (d == nullptr || len < kTavRowSize || detail::load_le_u16(d + kTsOffVersion) != kShmRowVersion) {
    return std::nullopt;
  }
  using protocol::load_le_i64;
  using protocol::load_le_u64;
  TavslamStatusRow r;
  r.tavslam_instance = load_le_u64(d + kTsOffInstance);
  r.counter = load_le_u64(d + kTsOffCounter);
  r.ready = d[kTsOffReady];
  r.ready_cam_mask = d[kTsOffReadyCamMask];
  r.locked_cam_mask = d[kTsOffLockedCamMask];
  r.match_outcome = d[kTsOffMatchOutcome];
  r.request_reason = detail::load_le_u32(d + kTsOffRequestReason);
  r.request_n = load_le_i64(d + kTsOffRequestN);
  r.matched_session_n = load_le_i64(d + kTsOffMatchedSessionN);
  r.matched_orin_sid = load_le_u64(d + kTsOffMatchedOrinSid);
  r.matched_start_seq = load_le_i64(d + kTsOffMatchedStartSeq);
  r.matched_start_stamp_bits = load_le_u64(d + kTsOffMatchedStartStamp);
  return r;
}

}  // namespace spine::session
