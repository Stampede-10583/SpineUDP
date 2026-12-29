// The fused-pose ring record: offsets, exact stamp bits, zero padding, short input rejected.
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <limits>

#include "spine_link/ring_records.hpp"

using spine::ring::FusedPoseRecord;

TEST(RingRecords, FusedPoseRoundTripKeepsStampBits)
{
  FusedPoseRecord in;
  in.controller_timestamp = std::bit_cast<double>(std::uint64_t{0x40C3880000000123ULL});
  in.trigger_seq = -7;
  in.x = 1.25;
  in.y = -2.5;
  in.theta = 3.0;
  in.valid = true;
  std::array<std::uint8_t, spine::ring::kPoseRecSize> buf;
  buf.fill(0xAB);
  spine::ring::encode_fused_pose(in, buf.data());
  FusedPoseRecord out;
  ASSERT_TRUE(spine::ring::decode_fused_pose(buf.data(), buf.size(), out));
  EXPECT_EQ(std::bit_cast<std::uint64_t>(out.controller_timestamp),
    std::bit_cast<std::uint64_t>(in.controller_timestamp));
  EXPECT_EQ(out.trigger_seq, -7);
  EXPECT_EQ(out.x, 1.25);
  EXPECT_EQ(out.y, -2.5);
  EXPECT_EQ(out.theta, 3.0);
  EXPECT_TRUE(out.valid);
  for (std::size_t i = spine::ring::kPoseRecOffValid + 1; i < buf.size(); ++i) {
    EXPECT_EQ(buf[i], 0) << "padding byte " << i;
  }
}

TEST(RingRecords, FusedPoseLittleEndianOffsets)
{
  FusedPoseRecord in;
  in.trigger_seq = 0x0102030405060708LL;
  in.valid = false;
  std::array<std::uint8_t, spine::ring::kPoseRecSize> buf{};
  spine::ring::encode_fused_pose(in, buf.data());
  EXPECT_EQ(buf[8], 0x08);
  EXPECT_EQ(buf[15], 0x01);
  EXPECT_EQ(buf[40], 0);
}

TEST(RingRecords, FusedPosePaddingIgnoredAndShortRejected)
{
  std::array<std::uint8_t, spine::ring::kPoseRecSize> buf{};
  FusedPoseRecord in;
  in.valid = true;
  spine::ring::encode_fused_pose(in, buf.data());
  buf[47] = 0xFF;
  FusedPoseRecord out;
  ASSERT_TRUE(spine::ring::decode_fused_pose(buf.data(), buf.size(), out));
  EXPECT_TRUE(out.valid);
  EXPECT_FALSE(spine::ring::decode_fused_pose(buf.data(), buf.size() - 1, out));
}

TEST(RingRecords, RecordTypesFitPerTypeCounters)
{
  EXPECT_LT(spine::ring::kFusedPose, 8);
  EXPECT_LT(spine::ring::kStream4, 8);
  EXPECT_EQ(spine::ring::kStream3, 3);
  EXPECT_EQ(spine::ring::kStream4, 4);
}
