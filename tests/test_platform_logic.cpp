// Host tests for the hardware-free pieces of the STM32 platform layer.
#include <gtest/gtest.h>

#include <array>
#include <vector>

#include "core/math/counter.hpp"
#include "core/storage/record_log.hpp"
#include "core/telemetry/tx_queue.hpp"

using core::math::CounterExtender16;
using core::storage::kErasedWord;
using core::storage::kLevelTag;
using core::storage::scan_log;
using core::telemetry::TxQueue;

// ---- 16 -> 32 bit encoder extension ----------------------------------------------------------

TEST(CounterExtender16, ForwardAcrossWrap) {
  CounterExtender16 c;
  c.reset(65530);
  EXPECT_EQ(c.update(65535), 5);
  EXPECT_EQ(c.update(4), 10);  // 65535 -> 4 is +5 more, across the wrap
}

TEST(CounterExtender16, BackwardAcrossWrap) {
  CounterExtender16 c;
  c.reset(3);
  EXPECT_EQ(c.update(65533), -6);  // 3 -> 65533 is -6
  EXPECT_EQ(c.update(65500), -39);
}

TEST(CounterExtender16, LongRunMatchesTrueCountAndWrapsModularly) {
  CounterExtender16 c;
  c.reset(0);
  uint16_t hw = 0;
  int64_t truth = 0;
  int32_t out = 0;
  for (int i = 0; i < 200000; ++i) {  // 200k steps of +30000 counts: far beyond 2^32 total
    hw = static_cast<uint16_t>(hw + 30000u);
    truth += 30000;
    out = c.update(hw);
  }
  EXPECT_EQ(static_cast<uint32_t>(out), static_cast<uint32_t>(truth));  // equal mod 2^32
}

// ---- TX double buffer --------------------------------------------------------------------------

TEST(TxQueue, SendsInOrderAndDoubleBuffers) {
  TxQueue<16> q;
  const uint8_t a[] = {1, 2, 3};
  const uint8_t b[] = {4, 5};
  ASSERT_TRUE(q.push(a, sizeof a));
  const uint8_t* data = nullptr;
  size_t n = 0;
  ASSERT_TRUE(q.take(data, n));
  EXPECT_EQ(n, 3u);
  EXPECT_EQ(data[0], 1);
  // While the DMA sends buffer A, new frames go to buffer B without touching A.
  ASSERT_TRUE(q.push(b, sizeof b));
  EXPECT_EQ(data[2], 3);
  EXPECT_FALSE(q.take(data, n));  // busy
  q.on_sent();
  ASSERT_TRUE(q.take(data, n));
  EXPECT_EQ(n, 2u);
  EXPECT_EQ(data[0], 4);
}

TEST(TxQueue, DropsWholeFramesWhenFullNeverPartial) {
  TxQueue<8> q;
  const uint8_t f[5] = {9, 9, 9, 9, 9};
  EXPECT_TRUE(q.push(f, 5));
  EXPECT_FALSE(q.push(f, 5));  // 10 > 8: dropped, buffer untouched
  EXPECT_EQ(q.dropped(), 1u);
  const uint8_t* data = nullptr;
  size_t n = 0;
  ASSERT_TRUE(q.take(data, n));
  EXPECT_EQ(n, 5u);
}

TEST(TxQueue, NothingToSendWhenEmpty) {
  TxQueue<8> q;
  const uint8_t* data = nullptr;
  size_t n = 0;
  EXPECT_FALSE(q.take(data, n));
  EXPECT_FALSE(q.busy());
}

// ---- Flash record log --------------------------------------------------------------------------

namespace {
constexpr size_t kSlots = 8;
std::array<uint32_t, 2 * kSlots> erased() {
  std::array<uint32_t, 2 * kSlots> w{};
  w.fill(kErasedWord);
  return w;
}
void program(std::array<uint32_t, 2 * kSlots>& w, size_t slot, float v) {
  w[2 * slot] &= core::storage::float_bits(v);  // flash programming can only clear bits
  w[2 * slot + 1] &= kLevelTag;
}
}  // namespace

TEST(RecordLog, EmptyRegionHasNoValue) {
  const auto w = erased();
  const auto r = scan_log(w.data(), kSlots);
  EXPECT_FALSE(r.has_value);
  EXPECT_EQ(r.next_free, 0u);
  EXPECT_FALSE(r.full(kSlots));
}

TEST(RecordLog, LatestValueWins) {
  auto w = erased();
  program(w, 0, 0.01f);
  program(w, 1, -0.02f);
  program(w, 2, 0.035f);
  const auto r = scan_log(w.data(), kSlots);
  ASSERT_TRUE(r.has_value);
  EXPECT_FLOAT_EQ(r.value, 0.035f);
  EXPECT_EQ(r.next_free, 3u);
}

TEST(RecordLog, TornWriteIsSkippedAndNeverReused) {
  auto w = erased();
  program(w, 0, 0.01f);
  w[2] = core::storage::float_bits(0.5f);  // power lost after the value word, before the tag
  const auto r = scan_log(w.data(), kSlots);
  ASSERT_TRUE(r.has_value);
  EXPECT_FLOAT_EQ(r.value, 0.01f);  // the torn record is ignored...
  EXPECT_EQ(r.next_free, 2u);       // ...and its slot is not handed out again
}

TEST(RecordLog, FullRegionIsReported) {
  auto w = erased();
  for (size_t i = 0; i < kSlots; ++i) program(w, i, static_cast<float>(i));
  const auto r = scan_log(w.data(), kSlots);
  EXPECT_TRUE(r.full(kSlots));
  EXPECT_FLOAT_EQ(r.value, 7.0f);
}

TEST(RecordLog, ZeroValueIsDistinctFromErased) {
  auto w = erased();
  program(w, 0, 0.0f);
  const auto r = scan_log(w.data(), kSlots);
  ASSERT_TRUE(r.has_value);
  EXPECT_EQ(r.value, 0.0f);
}
