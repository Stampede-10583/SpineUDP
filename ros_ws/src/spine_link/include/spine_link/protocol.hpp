// Spine link wire format: the coprocessor-side mirror of VisionLinkProtocol in
// src/main/java/frc/lib/SpineUDP/SpineUDP.java. Header-only, no ROS dependency.
//
// Keep in lockstep with VisionLinkProtocol, docs/spine-link.md and
// test/data/spine-link-vectors.txt. There is no version field on the wire.
//
// Rules this file holds to:
//   - Little-endian on the wire, always, independent of host byte order. Every field is loaded
//     and stored byte by byte at its absolute offset.
//   - Never cast a struct over a buffer.
//   - float64 fields move as their raw IEEE-754 bits (std::bit_cast to uint64_t), so a controller
//     timestamp read from Stream 3 and written to Stream 2 is bit-for-bit identical, NaN payloads
//     and -0.0 included. No arithmetic ever touches a timestamp here.
#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace spine::protocol
{

static_assert(std::numeric_limits<double>::is_iec559, "float64 fields must be IEEE-754 doubles");
static_assert(sizeof(double) == 8 && sizeof(std::uint64_t) == 8);

// ------------------------------------------------------------------------------------------
// Stream 1 - odometry (RIO -> Orin), 64 bytes
// ------------------------------------------------------------------------------------------
inline constexpr std::size_t kOdomSize = 64;
inline constexpr std::size_t kOdomOffSeq = 0;
inline constexpr std::size_t kOdomOffTimestamp = 8;
inline constexpr std::size_t kOdomOffX = 16;
inline constexpr std::size_t kOdomOffY = 24;
inline constexpr std::size_t kOdomOffTheta = 32;
inline constexpr std::size_t kOdomOffVx = 40;
inline constexpr std::size_t kOdomOffVy = 48;
inline constexpr std::size_t kOdomOffOmega = 56;

// ------------------------------------------------------------------------------------------
// Stream 2 - vision pose (Orin -> RIO), 40 bytes
// ------------------------------------------------------------------------------------------
inline constexpr std::size_t kPoseSize = 40;
inline constexpr std::size_t kPoseOffSeq = 0;
inline constexpr std::size_t kPoseOffTimestamp = 8;
inline constexpr std::size_t kPoseOffX = 16;
inline constexpr std::size_t kPoseOffY = 24;
inline constexpr std::size_t kPoseOffTheta = 32;

// ------------------------------------------------------------------------------------------
// Stream 3 - trigger table (RIO -> Orin), 88 bytes
// ------------------------------------------------------------------------------------------
inline constexpr std::size_t kTrigEntryCount = 5;
inline constexpr std::size_t kTrigEntryBase = 8;
inline constexpr std::size_t kTrigEntryStride = 16;
inline constexpr std::size_t kTrigSize = kTrigEntryBase + kTrigEntryCount * kTrigEntryStride;
inline constexpr std::size_t kTrigOffPacketSeq = 0;
inline constexpr std::int64_t kEmptyTriggerSeq = -1;  // unfilled slot; its timestamp is 0.0

constexpr std::size_t trig_off_trigger_seq(std::size_t i)
{
  return kTrigEntryBase + i * kTrigEntryStride;
}
constexpr std::size_t trig_off_timestamp(std::size_t i)
{
  return kTrigEntryBase + i * kTrigEntryStride + 8;
}

// ------------------------------------------------------------------------------------------
// Stream 4 - raw odometry (RIO -> Orin), 168 + 48*N bytes
//
// The offset functions are general (N = 1..8, the range the status bitfield can describe), so the
// shared golden vectors can test any N. This robot is fixed at kRawRobotModuleCount = 4 (360 B);
// the companion rejects any other count at startup.
// ------------------------------------------------------------------------------------------
inline constexpr std::size_t kRawMaxModules = 8;
inline constexpr std::size_t kRawRobotModuleCount = 4;
inline constexpr std::size_t kRawHeaderSize = 24;
inline constexpr std::size_t kRawModuleStride = 48;
inline constexpr std::size_t kRawPigeonSize = 88;
inline constexpr std::size_t kRawScImuSize = 56;

inline constexpr std::size_t kRawOffSeq = 0;
inline constexpr std::size_t kRawOffSampleTs = 8;
inline constexpr std::size_t kRawOffStatus = 16;

// Within module block i (relative to raw_off_module(i)).
inline constexpr std::size_t kRawModDrivePos = 0;
inline constexpr std::size_t kRawModDriveVel = 8;
inline constexpr std::size_t kRawModDriveCurrent = 16;
inline constexpr std::size_t kRawModDriveTs = 24;
inline constexpr std::size_t kRawModSteer = 32;
inline constexpr std::size_t kRawModSteerTs = 40;

// Within the Pigeon block (relative to raw_off_pigeon(n)).
inline constexpr std::size_t kRawPigGyroX = 0;
inline constexpr std::size_t kRawPigGyroY = 8;
inline constexpr std::size_t kRawPigGyroZ = 16;
inline constexpr std::size_t kRawPigGyroTs = 24;
inline constexpr std::size_t kRawPigAccelX = 32;
inline constexpr std::size_t kRawPigAccelY = 40;
inline constexpr std::size_t kRawPigAccelZ = 48;
inline constexpr std::size_t kRawPigAccelTs = 56;
inline constexpr std::size_t kRawPigAccumZ = 64;
inline constexpr std::size_t kRawPigYaw = 72;
inline constexpr std::size_t kRawPigYawTs = 80;

// Within the SystemCore IMU block (relative to raw_off_scimu(n)).
inline constexpr std::size_t kRawScGx = 0;
inline constexpr std::size_t kRawScGy = 8;
inline constexpr std::size_t kRawScGz = 16;
inline constexpr std::size_t kRawScAx = 24;
inline constexpr std::size_t kRawScAy = 32;
inline constexpr std::size_t kRawScAz = 40;
inline constexpr std::size_t kRawScTs = 48;

// status bits (1 = good). Bits 0-7: drive OK per module; 8-15: steer OK per module.
constexpr std::int64_t raw_status_drive_ok(std::size_t i) {return std::int64_t{1} << i;}
constexpr std::int64_t raw_status_steer_ok(std::size_t i) {return std::int64_t{1} << (8 + i);}
inline constexpr std::int64_t kRawStatusGyroOk = std::int64_t{1} << 16;
inline constexpr std::int64_t kRawStatusAccelOk = std::int64_t{1} << 17;
inline constexpr std::int64_t kRawStatusYawOk = std::int64_t{1} << 18;
inline constexpr std::int64_t kRawStatusScImuOk = std::int64_t{1} << 19;
inline constexpr std::int64_t kRawStatusEnabled = std::int64_t{1} << 20;

constexpr std::size_t raw_size(std::size_t n)
{
  return kRawHeaderSize + kRawModuleStride * n + kRawPigeonSize + kRawScImuSize;
}
constexpr std::size_t raw_off_module(std::size_t i) {return kRawHeaderSize + kRawModuleStride * i;}
constexpr std::size_t raw_off_pigeon(std::size_t n) {return kRawHeaderSize + kRawModuleStride * n;}
constexpr std::size_t raw_off_scimu(std::size_t n) {return raw_off_pigeon(n) + kRawPigeonSize;}
constexpr bool raw_module_count_ok(std::size_t n) {return n >= 1 && n <= kRawMaxModules;}
// What the companion accepts as its configured module count: exactly this robot's 4 (decision D3).
constexpr bool raw_robot_module_count_ok(std::int64_t n)
{
  return n == static_cast<std::int64_t>(kRawRobotModuleCount);
}

// Default ports (docs/spine-link.md section 1).
inline constexpr std::uint16_t kOdometryPort = 5801;
inline constexpr std::uint16_t kVisionPosePort = 5802;
inline constexpr std::uint16_t kTriggerTablePort = 5803;
inline constexpr std::uint16_t kRawOdometryPort = 5804;

static_assert(kOdomOffOmega + 8 == kOdomSize);
static_assert(kPoseOffTheta + 8 == kPoseSize);
static_assert(kTrigSize == 88);
static_assert(trig_off_timestamp(kTrigEntryCount - 1) + 8 == kTrigSize);
static_assert(kOdomSize % 8 == 0 && kPoseSize % 8 == 0 && kTrigSize % 8 == 0);
static_assert(raw_size(1) == 216 && raw_size(4) == 360 && raw_size(8) == 552);
static_assert(raw_off_pigeon(4) == 216 && raw_off_scimu(4) == 304);
static_assert(raw_off_module(3) + kRawModSteerTs + 8 == raw_off_pigeon(4));
static_assert(raw_off_pigeon(4) + kRawPigYawTs + 8 == raw_off_scimu(4));
static_assert(raw_off_scimu(4) + kRawScTs + 8 == raw_size(4));
static_assert(kRawStatusEnabled == (std::int64_t{1} << 20) && raw_status_steer_ok(7) == (1 << 15));

// ------------------------------------------------------------------------------------------
// Little-endian field access, independent of host byte order
// ------------------------------------------------------------------------------------------
inline std::uint64_t load_le_u64(const std::uint8_t * p)
{
  std::uint64_t v = 0;
  for (int i = 7; i >= 0; --i) {
    v = (v << 8) | p[i];
  }
  return v;
}

inline void store_le_u64(std::uint8_t * p, std::uint64_t v)
{
  for (int i = 0; i < 8; ++i) {
    p[i] = static_cast<std::uint8_t>(v >> (8 * i));
  }
}

inline std::int64_t load_le_i64(const std::uint8_t * p)
{
  return std::bit_cast<std::int64_t>(load_le_u64(p));
}

inline void store_le_i64(std::uint8_t * p, std::int64_t v)
{
  store_le_u64(p, std::bit_cast<std::uint64_t>(v));
}

inline double load_le_f64(const std::uint8_t * p)
{
  return std::bit_cast<double>(load_le_u64(p));
}

inline void store_le_f64(std::uint8_t * p, double v)
{
  store_le_u64(p, std::bit_cast<std::uint64_t>(v));
}

// ------------------------------------------------------------------------------------------
// Decoded packets
// ------------------------------------------------------------------------------------------
struct OdometryPacket
{
  std::int64_t seq = 0;
  double timestamp = 0.0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;
};

struct PosePacket
{
  std::int64_t seq = 0;
  double timestamp = 0.0;
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

struct TriggerEntry
{
  std::int64_t trigger_seq = kEmptyTriggerSeq;
  double timestamp = 0.0;
};

struct TriggerPacket
{
  std::int64_t packet_seq = 0;
  std::array<TriggerEntry, kTrigEntryCount> entries{};  // entries[0] is the most recent
};

// One Stream 4 packet. Per-module arrays are sized for the layout's maximum; only the first n
// (the module count the packet was decoded or is encoded with) are meaningful.
struct RawOdometryPacket
{
  using Modules = std::array<double, kRawMaxModules>;

  std::int64_t seq = 0;
  double sample_ts = 0.0;
  std::int64_t status = 0;
  Modules drive_pos{};
  Modules drive_vel{};
  Modules drive_current{};
  Modules drive_ts{};
  Modules steer{};
  Modules steer_ts{};
  double gyro_x = 0.0, gyro_y = 0.0, gyro_z = 0.0, gyro_ts = 0.0;
  double accel_x = 0.0, accel_y = 0.0, accel_z = 0.0, accel_ts = 0.0;
  double accum_z = 0.0, yaw = 0.0, yaw_ts = 0.0;
  double sc_gx = 0.0, sc_gy = 0.0, sc_gz = 0.0, sc_ax = 0.0, sc_ay = 0.0, sc_az = 0.0, sc_ts = 0.0;
};

// Decoders return nullopt unless the datagram is exactly the stream's size.
inline std::optional<OdometryPacket> decode_odometry(const std::uint8_t * d, std::size_t len)
{
  if (len != kOdomSize) {
    return std::nullopt;
  }
  OdometryPacket p;
  p.seq = load_le_i64(d + kOdomOffSeq);
  p.timestamp = load_le_f64(d + kOdomOffTimestamp);
  p.x = load_le_f64(d + kOdomOffX);
  p.y = load_le_f64(d + kOdomOffY);
  p.theta = load_le_f64(d + kOdomOffTheta);
  p.vx = load_le_f64(d + kOdomOffVx);
  p.vy = load_le_f64(d + kOdomOffVy);
  p.omega = load_le_f64(d + kOdomOffOmega);
  return p;
}

inline std::optional<PosePacket> decode_pose(const std::uint8_t * d, std::size_t len)
{
  if (len != kPoseSize) {
    return std::nullopt;
  }
  PosePacket p;
  p.seq = load_le_i64(d + kPoseOffSeq);
  p.timestamp = load_le_f64(d + kPoseOffTimestamp);
  p.x = load_le_f64(d + kPoseOffX);
  p.y = load_le_f64(d + kPoseOffY);
  p.theta = load_le_f64(d + kPoseOffTheta);
  return p;
}

inline std::optional<TriggerPacket> decode_trigger(const std::uint8_t * d, std::size_t len)
{
  if (len != kTrigSize) {
    return std::nullopt;
  }
  TriggerPacket p;
  p.packet_seq = load_le_i64(d + kTrigOffPacketSeq);
  for (std::size_t i = 0; i < kTrigEntryCount; ++i) {
    p.entries[i].trigger_seq = load_le_i64(d + trig_off_trigger_seq(i));
    p.entries[i].timestamp = load_le_f64(d + trig_off_timestamp(i));
  }
  return p;
}

// Returns nullopt unless 1 <= n <= kRawMaxModules and the datagram is exactly raw_size(n).
// Fields are copied as their raw bits; status passes through untouched (reserved bits included).
inline std::optional<RawOdometryPacket> decode_raw_odometry(
  const std::uint8_t * d, std::size_t len, std::size_t n)
{
  if (!raw_module_count_ok(n) || len != raw_size(n)) {
    return std::nullopt;
  }
  RawOdometryPacket p;
  p.seq = load_le_i64(d + kRawOffSeq);
  p.sample_ts = load_le_f64(d + kRawOffSampleTs);
  p.status = load_le_i64(d + kRawOffStatus);
  for (std::size_t i = 0; i < n; ++i) {
    const std::uint8_t * m = d + raw_off_module(i);
    p.drive_pos[i] = load_le_f64(m + kRawModDrivePos);
    p.drive_vel[i] = load_le_f64(m + kRawModDriveVel);
    p.drive_current[i] = load_le_f64(m + kRawModDriveCurrent);
    p.drive_ts[i] = load_le_f64(m + kRawModDriveTs);
    p.steer[i] = load_le_f64(m + kRawModSteer);
    p.steer_ts[i] = load_le_f64(m + kRawModSteerTs);
  }
  const std::uint8_t * g = d + raw_off_pigeon(n);
  p.gyro_x = load_le_f64(g + kRawPigGyroX);
  p.gyro_y = load_le_f64(g + kRawPigGyroY);
  p.gyro_z = load_le_f64(g + kRawPigGyroZ);
  p.gyro_ts = load_le_f64(g + kRawPigGyroTs);
  p.accel_x = load_le_f64(g + kRawPigAccelX);
  p.accel_y = load_le_f64(g + kRawPigAccelY);
  p.accel_z = load_le_f64(g + kRawPigAccelZ);
  p.accel_ts = load_le_f64(g + kRawPigAccelTs);
  p.accum_z = load_le_f64(g + kRawPigAccumZ);
  p.yaw = load_le_f64(g + kRawPigYaw);
  p.yaw_ts = load_le_f64(g + kRawPigYawTs);
  const std::uint8_t * c = d + raw_off_scimu(n);
  p.sc_gx = load_le_f64(c + kRawScGx);
  p.sc_gy = load_le_f64(c + kRawScGy);
  p.sc_gz = load_le_f64(c + kRawScGz);
  p.sc_ax = load_le_f64(c + kRawScAx);
  p.sc_ay = load_le_f64(c + kRawScAy);
  p.sc_az = load_le_f64(c + kRawScAz);
  p.sc_ts = load_le_f64(c + kRawScTs);
  return p;
}

// Writes raw_size(n) bytes. Returns false (writing nothing) unless 1 <= n <= kRawMaxModules.
inline bool encode_raw_odometry(std::uint8_t * d, const RawOdometryPacket & p, std::size_t n)
{
  if (!raw_module_count_ok(n)) {
    return false;
  }
  store_le_i64(d + kRawOffSeq, p.seq);
  store_le_f64(d + kRawOffSampleTs, p.sample_ts);
  store_le_i64(d + kRawOffStatus, p.status);
  for (std::size_t i = 0; i < n; ++i) {
    std::uint8_t * m = d + raw_off_module(i);
    store_le_f64(m + kRawModDrivePos, p.drive_pos[i]);
    store_le_f64(m + kRawModDriveVel, p.drive_vel[i]);
    store_le_f64(m + kRawModDriveCurrent, p.drive_current[i]);
    store_le_f64(m + kRawModDriveTs, p.drive_ts[i]);
    store_le_f64(m + kRawModSteer, p.steer[i]);
    store_le_f64(m + kRawModSteerTs, p.steer_ts[i]);
  }
  std::uint8_t * g = d + raw_off_pigeon(n);
  store_le_f64(g + kRawPigGyroX, p.gyro_x);
  store_le_f64(g + kRawPigGyroY, p.gyro_y);
  store_le_f64(g + kRawPigGyroZ, p.gyro_z);
  store_le_f64(g + kRawPigGyroTs, p.gyro_ts);
  store_le_f64(g + kRawPigAccelX, p.accel_x);
  store_le_f64(g + kRawPigAccelY, p.accel_y);
  store_le_f64(g + kRawPigAccelZ, p.accel_z);
  store_le_f64(g + kRawPigAccelTs, p.accel_ts);
  store_le_f64(g + kRawPigAccumZ, p.accum_z);
  store_le_f64(g + kRawPigYaw, p.yaw);
  store_le_f64(g + kRawPigYawTs, p.yaw_ts);
  std::uint8_t * c = d + raw_off_scimu(n);
  store_le_f64(c + kRawScGx, p.sc_gx);
  store_le_f64(c + kRawScGy, p.sc_gy);
  store_le_f64(c + kRawScGz, p.sc_gz);
  store_le_f64(c + kRawScAx, p.sc_ax);
  store_le_f64(c + kRawScAy, p.sc_ay);
  store_le_f64(c + kRawScAz, p.sc_az);
  store_le_f64(c + kRawScTs, p.sc_ts);
  return true;
}

inline void encode_odometry(std::uint8_t * d, const OdometryPacket & p)
{
  store_le_i64(d + kOdomOffSeq, p.seq);
  store_le_f64(d + kOdomOffTimestamp, p.timestamp);
  store_le_f64(d + kOdomOffX, p.x);
  store_le_f64(d + kOdomOffY, p.y);
  store_le_f64(d + kOdomOffTheta, p.theta);
  store_le_f64(d + kOdomOffVx, p.vx);
  store_le_f64(d + kOdomOffVy, p.vy);
  store_le_f64(d + kOdomOffOmega, p.omega);
}

inline void encode_pose(std::uint8_t * d, const PosePacket & p)
{
  store_le_i64(d + kPoseOffSeq, p.seq);
  store_le_f64(d + kPoseOffTimestamp, p.timestamp);
  store_le_f64(d + kPoseOffX, p.x);
  store_le_f64(d + kPoseOffY, p.y);
  store_le_f64(d + kPoseOffTheta, p.theta);
}

inline void encode_trigger(std::uint8_t * d, const TriggerPacket & p)
{
  store_le_i64(d + kTrigOffPacketSeq, p.packet_seq);
  for (std::size_t i = 0; i < kTrigEntryCount; ++i) {
    store_le_i64(d + trig_off_trigger_seq(i), p.entries[i].trigger_seq);
    store_le_f64(d + trig_off_timestamp(i), p.entries[i].timestamp);
  }
}

}  // namespace spine::protocol
