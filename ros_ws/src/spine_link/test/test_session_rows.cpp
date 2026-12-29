// Row codecs of the session handshake: the two NT int[] rows (section 9) and the two shm rows
// exchanged with TavSLAM (section 11). Golden bytes are written out by hand, independent of the
// encoder, so an offset or byte-order slip in either direction fails here.
#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "spine_link/session_rows.hpp"

using namespace spine::session;

namespace
{
std::vector<std::uint8_t> hex(const char * s)
{
  std::vector<std::uint8_t> out;
  auto nib = [](char c) -> int {
      if (c >= '0' && c <= '9') {return c - '0';}
      if (c >= 'A' && c <= 'F') {return c - 'A' + 10;}
      return -1;
    };
  int hi = -1;
  for (; *s; ++s) {
    const int v = nib(*s);
    if (v < 0) {continue;}
    if (hi < 0) {
      hi = v;
    } else {
      out.push_back(static_cast<std::uint8_t>(hi * 16 + v));
      hi = -1;
    }
  }
  return out;
}

// SpineSessionRow golden: every field distinct, multi-byte fields with distinct bytes.
const char * kSpineGolden =
  "01 00 00 00 05 00 00 00"   //  0 version | pad | state 5
  "08 07 06 05 04 03 02 01"   //  8 node_instance
  "18 17 16 15 14 13 12 11"   // 16 counter
  "28 27 26 25 24 23 22 21"   // 24 orin_sid
  "38 37 36 35 34 33 32 31"   // 32 rio_sid
  "FE FF FF FF FF FF FF FF"   // 40 session_n -2
  "02 01 00 00 00 00 00 00"   // 48 start_seq 0x102
  "01 00 00 00 00 00 F4 7F"   // 56 start_stamp: signalling NaN with payload 1
  "48 47 46 45 44 43 42 41"   // 64 for_tavslam_instance
  "58 57 56 55 54 53 52 51"   // 72 echo_tavslam_counter
  "01 02 00 00 0D 0C 0B 0A";  // 80 live | pause_k | pad | fault

SpineSessionRow spine_golden_row()
{
  SpineSessionRow r;
  r.state = 5;
  r.node_instance = 0x0102030405060708ULL;
  r.counter = 0x1112131415161718ULL;
  r.orin_sid = 0x2122232425262728ULL;
  r.rio_sid = 0x3132333435363738ULL;
  r.session_n = -2;
  r.start_seq = 0x102;
  r.start_stamp_bits = 0x7FF4000000000001ULL;
  r.for_tavslam_instance = 0x4142434445464748ULL;
  r.echo_tavslam_counter = 0x5152535455565758ULL;
  r.live = 1;
  r.pause_k = 2;
  r.fault = 0x0A0B0C0DU;
  return r;
}

const char * kTavGolden =
  "01 00 00 00 00 00 00 00"   //  0 version | pad
  "08 07 06 05 04 03 02 01"   //  8 tavslam_instance
  "18 17 16 15 14 13 12 11"   // 16 counter
  "01 03 02 01 05 00 00 00"   // 24 ready | ready_mask | locked_mask | outcome FOUND | reason 5
  "07 00 00 00 00 00 00 00"   // 32 request_n 7
  "FF FF FF FF FF FF FF FF"   // 40 matched_session_n -1
  "28 27 26 25 24 23 22 21"   // 48 matched_orin_sid
  "04 03 00 00 00 00 00 00"   // 56 matched_start_seq 0x304
  "00 00 00 00 00 00 00 80";  // 64 matched_start_stamp -0.0

TavslamStatusRow tav_golden_row()
{
  TavslamStatusRow r;
  r.tavslam_instance = 0x0102030405060708ULL;
  r.counter = 0x1112131415161718ULL;
  r.ready = 1;
  r.ready_cam_mask = 3;
  r.locked_cam_mask = 2;
  r.match_outcome = static_cast<std::uint8_t>(MatchOutcome::kFound);
  r.request_reason = kRequestReasonRingResync;
  r.request_n = 7;
  r.matched_session_n = -1;
  r.matched_orin_sid = 0x2122232425262728ULL;
  r.matched_start_seq = 0x304;
  r.matched_start_stamp_bits = 0x8000000000000000ULL;
  return r;
}
}  // namespace

// ------------------------------------------------------------------------------------------
// Codes on the wire
// ------------------------------------------------------------------------------------------
TEST(SessionRows, CodesAndSizesArePinned)
{
  EXPECT_EQ(kSpineRowSize, 88u);
  EXPECT_EQ(kTavRowSize, 72u);
  EXPECT_EQ(orin_idx::kLen, 14u);
  EXPECT_EQ(rio_idx::kLen, 13u);
  EXPECT_EQ(kRequestReasonRingResync, 5u);
  EXPECT_EQ(static_cast<int>(State::kBackoff), 6);
  EXPECT_EQ(static_cast<int>(State::kLive), 5);
  EXPECT_EQ(static_cast<int>(RioState::kLive), 3);
  EXPECT_EQ(static_cast<int>(Reason::kTavslamStale), 17);
  EXPECT_EQ(static_cast<int>(Fault::kTavslamNotReady), 4);
  EXPECT_EQ(static_cast<int>(Fault::kRingStaleProducer), 13);
  EXPECT_EQ(static_cast<int>(MatchOutcome::kNoLock), 3);
}

// ------------------------------------------------------------------------------------------
// NT rows
// ------------------------------------------------------------------------------------------
TEST(SessionRows, OrinRowEncodeFollowsSection9Table)
{
  OrinRow o;
  o.orin_sid = 101; o.hb = 102; o.state = 103; o.req_n = 104; o.echo_rio_sid = 105;
  o.echo_rio_hb = 106; o.tavslam_instance = 107; o.tavslam_cam_mask = 108;
  o.live_start_seq = 109; o.live_start_bits = 110; o.failures = 111; o.last_reason = 112;
  o.fault = 113;
  const OrinRowArray a = o.encode();
  EXPECT_EQ(a[0], 1);  // version
  for (std::size_t i = 1; i < a.size(); ++i) {
    EXPECT_EQ(a[i], static_cast<std::int64_t>(100 + i)) << "index " << i;
  }
  const auto back = OrinRow::parse(a.data(), a.size());
  ASSERT_TRUE(back.has_value());
  EXPECT_EQ(*back, o);
}

TEST(SessionRows, OrinRowParseRejectsBadInput)
{
  OrinRowArray a = OrinRow{}.encode();
  EXPECT_FALSE(OrinRow::parse(nullptr, 14).has_value());
  EXPECT_FALSE(OrinRow::parse(a.data(), 13).has_value());
  a[0] = 2;
  EXPECT_FALSE(OrinRow::parse(a.data(), a.size()).has_value());
}

TEST(SessionRows, RioRowParseFollowsSection9Table)
{
  std::array<std::int64_t, 13> v{};
  v[0] = 1;
  for (std::size_t i = 1; i < v.size(); ++i) {
    v[i] = static_cast<std::int64_t>(200 + i);
  }
  const auto r = RioRow::parse(v.data(), v.size());
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(r->rio_sid, 201);
  EXPECT_EQ(r->hb, 202);
  EXPECT_EQ(r->rio_state, 203);
  EXPECT_EQ(r->echo_orin_sid, 204);
  EXPECT_EQ(r->echo_orin_hb, 205);
  EXPECT_EQ(r->ans_n, 206);
  EXPECT_EQ(r->start_seq, 207);
  EXPECT_EQ(r->start_bits, 208);
  EXPECT_EQ(r->gap_k, 209);
  EXPECT_EQ(r->answers_last_minute, 210);
  EXPECT_EQ(r->fault, 211);
  EXPECT_EQ(r->enabled, 212);
  const RioRowArray back = r->encode();
  EXPECT_TRUE(std::equal(back.begin(), back.end(), v.begin()));
}

TEST(SessionRows, RioRowParseRejectsVersionAndLength)
{
  std::array<std::int64_t, 14> v{};
  v[0] = 1;
  EXPECT_TRUE(RioRow::parse(v.data(), 13).has_value());
  EXPECT_TRUE(RioRow::parse(v.data(), 14).has_value());  // longer: extra ignored
  EXPECT_FALSE(RioRow::parse(v.data(), 12).has_value());
  EXPECT_FALSE(RioRow::parse(nullptr, 13).has_value());
  v[0] = 0;
  EXPECT_FALSE(RioRow::parse(v.data(), 13).has_value());
  v[0] = 2;
  EXPECT_FALSE(RioRow::parse(v.data(), 13).has_value());
}

TEST(SessionRows, NtRowsCarryFullInt64BitPatterns)
{
  // start_bits of a NaN with payload and -1 sentinels survive both directions unchanged.
  std::array<std::int64_t, 13> v{};
  v[0] = 1;
  v[rio_idx::kStartSeq] = -1;
  v[rio_idx::kStartBits] = static_cast<std::int64_t>(0xFFF8000000000ABCULL);
  const auto r = RioRow::parse(v.data(), v.size());
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(r->start_seq, -1);
  EXPECT_EQ(static_cast<std::uint64_t>(r->start_bits), 0xFFF8000000000ABCULL);
}

// ------------------------------------------------------------------------------------------
// SpineSessionRow
// ------------------------------------------------------------------------------------------
TEST(SessionRows, SpineRowEncodeMatchesGoldenBytes)
{
  const auto golden = hex(kSpineGolden);
  ASSERT_EQ(golden.size(), kSpineRowSize);
  std::array<std::uint8_t, kSpineRowSize> buf{};
  ASSERT_TRUE(encode_spine_session_row(spine_golden_row(), buf.data(), buf.size()));
  for (std::size_t i = 0; i < kSpineRowSize; ++i) {
    EXPECT_EQ(buf[i], golden[i]) << "byte " << i;
  }
}

TEST(SessionRows, SpineRowDecodeMatchesGoldenRowAndKeepsNaNBits)
{
  const auto golden = hex(kSpineGolden);
  const auto r = decode_spine_session_row(golden.data(), golden.size());
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(*r, spine_golden_row());
  EXPECT_EQ(r->start_stamp_bits, 0x7FF4000000000001ULL);
}

TEST(SessionRows, SpineRowPaddingWrittenAsZero)
{
  std::array<std::uint8_t, kSpineRowSize> buf;
  buf.fill(0xAA);
  ASSERT_TRUE(encode_spine_session_row(spine_golden_row(), buf.data(), buf.size()));
  EXPECT_EQ(buf[2], 0);
  EXPECT_EQ(buf[3], 0);
  EXPECT_EQ(buf[82], 0);
  EXPECT_EQ(buf[83], 0);
}

TEST(SessionRows, SpineRowPaddingIgnoredOnRead)
{
  auto bytes = hex(kSpineGolden);
  bytes[2] = 0xFF;
  bytes[3] = 0xEE;
  bytes[82] = 0xDD;
  bytes[83] = 0xCC;
  const auto r = decode_spine_session_row(bytes.data(), bytes.size());
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(*r, spine_golden_row());
}

TEST(SessionRows, SpineRowRejectsVersionAndShortBuffer)
{
  auto bytes = hex(kSpineGolden);
  EXPECT_FALSE(decode_spine_session_row(bytes.data(), kSpineRowSize - 1).has_value());
  EXPECT_FALSE(decode_spine_session_row(nullptr, kSpineRowSize).has_value());
  bytes.push_back(0x99);  // longer: accepted
  EXPECT_TRUE(decode_spine_session_row(bytes.data(), bytes.size()).has_value());
  bytes[0] = 2;
  EXPECT_FALSE(decode_spine_session_row(bytes.data(), bytes.size()).has_value());
  bytes[0] = 1;
  bytes[1] = 1;  // version 0x0101: the high byte counts too
  EXPECT_FALSE(decode_spine_session_row(bytes.data(), bytes.size()).has_value());

  std::array<std::uint8_t, kSpineRowSize> buf;
  buf.fill(0x5A);
  EXPECT_FALSE(encode_spine_session_row(spine_golden_row(), buf.data(), kSpineRowSize - 1));
  for (auto b : buf) {
    EXPECT_EQ(b, 0x5A);  // nothing written
  }
}

// ------------------------------------------------------------------------------------------
// TavslamStatusRow
// ------------------------------------------------------------------------------------------
TEST(SessionRows, TavRowEncodeMatchesGoldenBytes)
{
  const auto golden = hex(kTavGolden);
  ASSERT_EQ(golden.size(), kTavRowSize);
  std::array<std::uint8_t, kTavRowSize> buf{};
  ASSERT_TRUE(encode_tavslam_status_row(tav_golden_row(), buf.data(), buf.size()));
  for (std::size_t i = 0; i < kTavRowSize; ++i) {
    EXPECT_EQ(buf[i], golden[i]) << "byte " << i;
  }
}

TEST(SessionRows, TavRowDecodeMatchesGoldenRowAndKeepsStampBits)
{
  const auto golden = hex(kTavGolden);
  const auto r = decode_tavslam_status_row(golden.data(), golden.size());
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(*r, tav_golden_row());
  EXPECT_EQ(r->matched_start_stamp_bits, 0x8000000000000000ULL);  // -0.0, not +0.0
}

TEST(SessionRows, TavRowPaddingWrittenAsZero)
{
  std::array<std::uint8_t, kTavRowSize> buf;
  buf.fill(0xAA);
  ASSERT_TRUE(encode_tavslam_status_row(tav_golden_row(), buf.data(), buf.size()));
  for (std::size_t i = 2; i < 8; ++i) {
    EXPECT_EQ(buf[i], 0) << "byte " << i;
  }
}

TEST(SessionRows, TavRowPaddingIgnoredOnRead)
{
  auto bytes = hex(kTavGolden);
  for (std::size_t i = 2; i < 8; ++i) {
    bytes[i] = static_cast<std::uint8_t>(0xF0 + i);
  }
  const auto r = decode_tavslam_status_row(bytes.data(), bytes.size());
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(*r, tav_golden_row());
}

TEST(SessionRows, TavRowRejectsVersionAndShortBuffer)
{
  auto bytes = hex(kTavGolden);
  EXPECT_FALSE(decode_tavslam_status_row(bytes.data(), kTavRowSize - 1).has_value());
  EXPECT_FALSE(decode_tavslam_status_row(nullptr, kTavRowSize).has_value());
  bytes[0] = 0;
  EXPECT_FALSE(decode_tavslam_status_row(bytes.data(), bytes.size()).has_value());
  bytes[0] = 1;
  bytes[1] = 1;
  EXPECT_FALSE(decode_tavslam_status_row(bytes.data(), bytes.size()).has_value());

  std::array<std::uint8_t, kTavRowSize> buf;
  buf.fill(0x5A);
  EXPECT_FALSE(encode_tavslam_status_row(tav_golden_row(), buf.data(), kTavRowSize - 1));
  for (auto b : buf) {
    EXPECT_EQ(b, 0x5A);
  }
}
