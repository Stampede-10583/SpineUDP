#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "spine_link/protocol.hpp"
#include "vectors.hpp"

namespace p = spine::protocol;
using spine::test::as_f64;
using spine::test::as_i64;

namespace
{

std::uint64_t bits(double d) {return std::bit_cast<std::uint64_t>(d);}

void expect_f64(const spine::test::Vector & v, const std::string & key, double actual)
{
  EXPECT_EQ(bits(as_f64(v.fields.at(key))), bits(actual)) << v.stream << " " << v.name << " " << key;
}

void expect_i64(const spine::test::Vector & v, const std::string & key, std::int64_t actual)
{
  EXPECT_EQ(as_i64(v.fields.at(key)), actual) << v.stream << " " << v.name << " " << key;
}

}  // namespace

TEST(Protocol, GoldenVectorsDecodeAndReencodeBitIdentically)
{
  const auto vectors = spine::test::load_vectors(SPINE_VECTORS_FILE);
  int odom = 0, pose = 0, trig = 0, raw = 0;
  for (const auto & v : vectors) {
    SCOPED_TRACE(v.stream + " " + v.name);
    std::vector<std::uint8_t> out(v.expect.size(), 0xAA);
    if (v.stream == "odom") {
      ++odom;
      ASSERT_EQ(v.fields.size(), 8u);
      auto d = p::decode_odometry(v.expect.data(), v.expect.size());
      ASSERT_TRUE(d);
      expect_i64(v, "seq", d->seq);
      expect_f64(v, "timestamp", d->timestamp);
      expect_f64(v, "x", d->x);
      expect_f64(v, "y", d->y);
      expect_f64(v, "theta", d->theta);
      expect_f64(v, "vx", d->vx);
      expect_f64(v, "vy", d->vy);
      expect_f64(v, "omega", d->omega);
      p::OdometryPacket e{as_i64(v.fields.at("seq")), as_f64(v.fields.at("timestamp")),
        as_f64(v.fields.at("x")), as_f64(v.fields.at("y")), as_f64(v.fields.at("theta")),
        as_f64(v.fields.at("vx")), as_f64(v.fields.at("vy")), as_f64(v.fields.at("omega"))};
      p::encode_odometry(out.data(), e);
    } else if (v.stream == "pose") {
      ++pose;
      ASSERT_EQ(v.fields.size(), 5u);
      auto d = p::decode_pose(v.expect.data(), v.expect.size());
      ASSERT_TRUE(d);
      expect_i64(v, "seq", d->seq);
      expect_f64(v, "timestamp", d->timestamp);
      expect_f64(v, "x", d->x);
      expect_f64(v, "y", d->y);
      expect_f64(v, "theta", d->theta);
      p::PosePacket e{as_i64(v.fields.at("seq")), as_f64(v.fields.at("timestamp")),
        as_f64(v.fields.at("x")), as_f64(v.fields.at("y")), as_f64(v.fields.at("theta"))};
      p::encode_pose(out.data(), e);
    } else if (v.stream == "trig") {
      ++trig;
      ASSERT_EQ(v.fields.size(), 11u);
      auto d = p::decode_trigger(v.expect.data(), v.expect.size());
      ASSERT_TRUE(d);
      expect_i64(v, "packetSeq", d->packet_seq);
      p::TriggerPacket e;
      e.packet_seq = as_i64(v.fields.at("packetSeq"));
      for (std::size_t i = 0; i < p::kTrigEntryCount; ++i) {
        const auto si = "triggerSeq[" + std::to_string(i) + "]";
        const auto ti = "timestamp[" + std::to_string(i) + "]";
        expect_i64(v, si, d->entries[i].trigger_seq);
        expect_f64(v, ti, d->entries[i].timestamp);
        e.entries[i] = {as_i64(v.fields.at(si)), as_f64(v.fields.at(ti))};
      }
      p::encode_trigger(out.data(), e);
    } else if (v.stream == "raw") {
      ++raw;
      ASSERT_TRUE(v.fields.count("n")) << "raw vectors need n=";
      const auto n = static_cast<std::size_t>(as_i64(v.fields.at("n")));
      ASSERT_TRUE(p::raw_module_count_ok(n));
      ASSERT_EQ(v.expect.size(), p::raw_size(n));
      ASSERT_EQ(v.fields.size(), 1u + 3u + 6u * n + 18u);  // n= plus every wire field
      auto d = p::decode_raw_odometry(v.expect.data(), v.expect.size(), n);
      ASSERT_TRUE(d);
      expect_i64(v, "seq", d->seq);
      expect_f64(v, "sample_ts", d->sample_ts);
      expect_i64(v, "status", d->status);
      p::RawOdometryPacket e;
      e.seq = as_i64(v.fields.at("seq"));
      e.sample_ts = as_f64(v.fields.at("sample_ts"));
      e.status = as_i64(v.fields.at("status"));
      for (std::size_t i = 0; i < n; ++i) {
        const auto k = [i](const char * f) {return std::string(f) + "[" + std::to_string(i) + "]";};
        expect_f64(v, k("drive_pos"), d->drive_pos[i]);
        expect_f64(v, k("drive_vel"), d->drive_vel[i]);
        expect_f64(v, k("drive_current"), d->drive_current[i]);
        expect_f64(v, k("drive_ts"), d->drive_ts[i]);
        expect_f64(v, k("steer"), d->steer[i]);
        expect_f64(v, k("steer_ts"), d->steer_ts[i]);
        e.drive_pos[i] = as_f64(v.fields.at(k("drive_pos")));
        e.drive_vel[i] = as_f64(v.fields.at(k("drive_vel")));
        e.drive_current[i] = as_f64(v.fields.at(k("drive_current")));
        e.drive_ts[i] = as_f64(v.fields.at(k("drive_ts")));
        e.steer[i] = as_f64(v.fields.at(k("steer")));
        e.steer_ts[i] = as_f64(v.fields.at(k("steer_ts")));
      }
      const std::pair<const char *, double p::RawOdometryPacket::*> scalars[] = {
        {"gyro_x", &p::RawOdometryPacket::gyro_x}, {"gyro_y", &p::RawOdometryPacket::gyro_y},
        {"gyro_z", &p::RawOdometryPacket::gyro_z}, {"gyro_ts", &p::RawOdometryPacket::gyro_ts},
        {"accel_x", &p::RawOdometryPacket::accel_x}, {"accel_y", &p::RawOdometryPacket::accel_y},
        {"accel_z", &p::RawOdometryPacket::accel_z}, {"accel_ts", &p::RawOdometryPacket::accel_ts},
        {"accum_z", &p::RawOdometryPacket::accum_z}, {"yaw", &p::RawOdometryPacket::yaw},
        {"yaw_ts", &p::RawOdometryPacket::yaw_ts}, {"sc_gx", &p::RawOdometryPacket::sc_gx},
        {"sc_gy", &p::RawOdometryPacket::sc_gy}, {"sc_gz", &p::RawOdometryPacket::sc_gz},
        {"sc_ax", &p::RawOdometryPacket::sc_ax}, {"sc_ay", &p::RawOdometryPacket::sc_ay},
        {"sc_az", &p::RawOdometryPacket::sc_az}, {"sc_ts", &p::RawOdometryPacket::sc_ts},
      };
      for (const auto & [key, member] : scalars) {
        expect_f64(v, key, (*d).*member);
        e.*member = as_f64(v.fields.at(key));
      }
      ASSERT_TRUE(p::encode_raw_odometry(out.data(), e, n));
    } else {
      FAIL() << "unknown stream " << v.stream;
    }
    EXPECT_EQ(out, v.expect) << "re-encode differs";
  }
  EXPECT_GT(odom, 0);
  EXPECT_GT(pose, 0);
  EXPECT_GT(trig, 0);
  EXPECT_GT(raw, 0);
}

// A timestamp read out of Stream 3 and written into Stream 2 must come back as the same 8 bytes,
// for every double, including the awkward ones.
TEST(Protocol, TimestampEchoIsBitExact)
{
  const double cases[] = {
    0.0, -0.0, 12.345678901234567,
    std::numeric_limits<double>::denorm_min(),
    std::numeric_limits<double>::min(),
    std::numeric_limits<double>::max(),
    std::bit_cast<double>(std::uint64_t{0x405FFFFFFFFFFFFF}),  // every mantissa bit set
    std::bit_cast<double>(std::uint64_t{0x7FF8000000000123}),  // quiet NaN with a payload
    std::bit_cast<double>(std::uint64_t{0x7FF0000000000001}),  // signalling NaN
    std::numeric_limits<double>::infinity(),
  };
  for (double ts : cases) {
    std::uint8_t trig[p::kTrigSize] = {};
    p::TriggerPacket tp;
    tp.entries[0] = {7, ts};
    p::encode_trigger(trig, tp);
    auto decoded = p::decode_trigger(trig, sizeof(trig));
    ASSERT_TRUE(decoded);

    std::uint8_t pose[p::kPoseSize] = {};
    p::encode_pose(pose, {1, decoded->entries[0].timestamp, 1.0, 2.0, 3.0});
    EXPECT_EQ(0, std::memcmp(pose + p::kPoseOffTimestamp, trig + p::trig_off_timestamp(0), 8))
      << std::hex << bits(ts);
  }
}

TEST(Protocol, ByteOrderIsLittleEndianRegardlessOfHost)
{
  std::uint8_t b[8];
  p::store_le_u64(b, 0x0102030405060708ULL);
  const std::uint8_t expected[8] = {8, 7, 6, 5, 4, 3, 2, 1};
  EXPECT_EQ(0, std::memcmp(b, expected, 8));
  EXPECT_EQ(p::load_le_u64(b), 0x0102030405060708ULL);
  p::store_le_i64(b, -2);
  EXPECT_EQ(b[0], 0xFE);
  EXPECT_EQ(b[7], 0xFF);
  EXPECT_EQ(p::load_le_i64(b), -2);
}

TEST(Protocol, WrongLengthIsRejected)
{
  std::uint8_t buf[128] = {};
  EXPECT_FALSE(p::decode_odometry(buf, p::kOdomSize - 1));
  EXPECT_FALSE(p::decode_odometry(buf, p::kOdomSize + 1));
  EXPECT_FALSE(p::decode_pose(buf, p::kPoseSize + 8));
  EXPECT_FALSE(p::decode_trigger(buf, p::kTrigSize - 8));
  EXPECT_TRUE(p::decode_odometry(buf, p::kOdomSize));
  EXPECT_TRUE(p::decode_pose(buf, p::kPoseSize));
  EXPECT_TRUE(p::decode_trigger(buf, p::kTrigSize));
}

TEST(Protocol, RawOdometryRejectsWrongLengthAndModuleCount)
{
  std::vector<std::uint8_t> buf(p::raw_size(p::kRawMaxModules) + 8, 0);
  const std::size_t n = p::kRawRobotModuleCount;
  EXPECT_TRUE(p::decode_raw_odometry(buf.data(), p::raw_size(n), n));
  EXPECT_FALSE(p::decode_raw_odometry(buf.data(), p::raw_size(n) - 8, n));
  EXPECT_FALSE(p::decode_raw_odometry(buf.data(), p::raw_size(n) + 1, n));
  // A 4-module packet read as a 5-module one is a length mismatch, not a misparse.
  EXPECT_FALSE(p::decode_raw_odometry(buf.data(), p::raw_size(4), 5));
  EXPECT_FALSE(p::decode_raw_odometry(buf.data(), p::raw_size(0), 0));
  EXPECT_FALSE(p::decode_raw_odometry(buf.data(), p::raw_size(9), 9));
  EXPECT_FALSE(p::encode_raw_odometry(buf.data(), p::RawOdometryPacket{}, 0));
  EXPECT_FALSE(p::encode_raw_odometry(buf.data(), p::RawOdometryPacket{}, 9));
}

// sample_ts and every stamp field are float64 controller times; they cross the codec bit-exact.
TEST(Protocol, RawOdometryStampsAreBitExact)
{
  const double ts = std::bit_cast<double>(std::uint64_t{0x405FFFFFFFFFFFFF});
  p::RawOdometryPacket in;
  in.seq = 42;
  in.sample_ts = ts;
  in.status = std::int64_t{0x1FFFFF};
  for (std::size_t i = 0; i < p::kRawRobotModuleCount; ++i) {
    in.drive_ts[i] = ts;
    in.steer_ts[i] = ts;
  }
  in.gyro_ts = in.accel_ts = in.yaw_ts = ts;
  in.sc_ts = std::bit_cast<double>(std::uint64_t{0x7FF80000DEADBEEF});
  std::uint8_t buf[p::raw_size(p::kRawRobotModuleCount)];
  ASSERT_TRUE(p::encode_raw_odometry(buf, in, p::kRawRobotModuleCount));
  auto out = p::decode_raw_odometry(buf, sizeof(buf), p::kRawRobotModuleCount);
  ASSERT_TRUE(out);
  EXPECT_EQ(bits(out->sample_ts), bits(ts));
  EXPECT_EQ(bits(out->drive_ts[3]), bits(ts));
  EXPECT_EQ(bits(out->yaw_ts), bits(ts));
  EXPECT_EQ(bits(out->sc_ts), std::uint64_t{0x7FF80000DEADBEEF});
  EXPECT_EQ(out->status, std::int64_t{0x1FFFFF});
}

// The companion's raw_module_count parameter: this robot is fixed at 4 (decision D3), even though
// the layout functions are general for the library vectors.
TEST(Protocol, CompanionAcceptsOnlyFourModules)
{
  EXPECT_TRUE(p::raw_robot_module_count_ok(4));
  for (std::int64_t bad : {-1, 0, 1, 3, 5, 8, 9}) {
    EXPECT_FALSE(p::raw_robot_module_count_ok(bad)) << bad;
  }
}
