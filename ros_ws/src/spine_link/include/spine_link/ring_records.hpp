// Record types and the fused-pose record carried in the shared-memory rings between the companion
// and TavSLAM's process (docs/shm-ring.md section 3; confirmed by tavslam-agent 2026-12-13).
//
//   ring              producer             consumer               record types
//   /spine.data       companion UDP thr.   TavSLAM                kStream3, kStream4 (verbatim)
//   /spine.session    companion ring thr.  TavSLAM                kSpineSessionRow (session_rows.hpp)
//   /tavslam.session  TavSLAM liveness     companion ring thr.    kTavslamStatusRow (session_rows.hpp)
//   /tavslam.pose     TavSLAM estimator    companion ring thr.    kFusedPose (below)
//
// No record carries an Orin time (D3). The fused pose's controller_timestamp is the RIO's own float64,
// stored as its exact 8 bytes.
#pragma once

#include <cstddef>
#include <cstdint>

#include "spine_link/protocol.hpp"

namespace spine::ring
{

// Ring names (POSIX shm). The producer creates and owns its ring and does not unlink it on exit:
// a consumer still mapped sees the stale heartbeat and reopens; the next producer reuses it.
inline constexpr const char * kDataRing = "/spine.data";
inline constexpr const char * kSpineSessionRing = "/spine.session";
inline constexpr const char * kTavslamSessionRing = "/tavslam.session";
inline constexpr const char * kTavslamPoseRing = "/tavslam.pose";

// Record types (slot `type`; below 8 so the ring's per-type lost counters cover them).
enum RecordType : std::uint16_t
{
  kSpineSessionRow = 1,
  kTavslamStatusRow = 2,
  kStream3 = 3,
  kStream4 = 4,
  kFusedPose = 5,
};

// Sizes (PLACEHOLDER capacities; docs/shm-ring.md section 5).
inline constexpr std::size_t kDataSlotPayload = 360;     // the larger of Stream 3 (88) and 4 (360)
inline constexpr std::size_t kDataCapacity = 2048;       // about 7.8 s at 260 records/s
inline constexpr std::size_t kSessionSlotPayload = 96;   // rows are 88 and 72 B
// The companion writes a row on every change (its heartbeat, each RIO row echo, each TavSLAM
// counter echo) plus every t_hb: about 30-50 rows/s (ROUGH, review 2026-12-13), so 256 slots hold
// about 5-8 s. A TavSLAM poll stall longer than that is a RING_FULL fault and a gap.
inline constexpr std::size_t kSessionCapacity = 256;
inline constexpr std::size_t kPoseSlotPayload = 48;
inline constexpr std::size_t kPoseCapacity = 256;        // about 4 s at one pose per trigger

// FusedPose record, 48 B little-endian:
//   0 f64 controller_timestamp (bits verbatim) | 8 i64 trigger_seq | 16 f64 x | 24 f64 y |
//   32 f64 theta | 40 u8 valid | 41..47 zero on write, ignored on read
inline constexpr std::size_t kPoseRecOffTimestamp = 0;
inline constexpr std::size_t kPoseRecOffTriggerSeq = 8;
inline constexpr std::size_t kPoseRecOffX = 16;
inline constexpr std::size_t kPoseRecOffY = 24;
inline constexpr std::size_t kPoseRecOffTheta = 32;
inline constexpr std::size_t kPoseRecOffValid = 40;
inline constexpr std::size_t kPoseRecSize = 48;
static_assert(kPoseRecSize <= kPoseSlotPayload);

struct FusedPoseRecord
{
  double controller_timestamp = 0.0;
  std::int64_t trigger_seq = 0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  bool valid = false;
};

inline void encode_fused_pose(const FusedPoseRecord & r, std::uint8_t * d)
{
  for (std::size_t i = 0; i < kPoseRecSize; ++i) {
    d[i] = 0;
  }
  protocol::store_le_f64(d + kPoseRecOffTimestamp, r.controller_timestamp);
  protocol::store_le_i64(d + kPoseRecOffTriggerSeq, r.trigger_seq);
  protocol::store_le_f64(d + kPoseRecOffX, r.x);
  protocol::store_le_f64(d + kPoseRecOffY, r.y);
  protocol::store_le_f64(d + kPoseRecOffTheta, r.theta);
  d[kPoseRecOffValid] = r.valid ? 1 : 0;
}

// False if len is short. Padding is ignored.
inline bool decode_fused_pose(const std::uint8_t * d, std::size_t len, FusedPoseRecord & r)
{
  if (len < kPoseRecSize) {
    return false;
  }
  r.controller_timestamp = protocol::load_le_f64(d + kPoseRecOffTimestamp);
  r.trigger_seq = protocol::load_le_i64(d + kPoseRecOffTriggerSeq);
  r.x = protocol::load_le_f64(d + kPoseRecOffX);
  r.y = protocol::load_le_f64(d + kPoseRecOffY);
  r.theta = protocol::load_le_f64(d + kPoseRecOffTheta);
  r.valid = d[kPoseRecOffValid] != 0;
  return true;
}

}  // namespace spine::ring
