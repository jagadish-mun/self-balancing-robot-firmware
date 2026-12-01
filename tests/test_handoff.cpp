#include <gtest/gtest.h>

#include "core/control/pid.hpp"
#include "core/sync/handoff.hpp"

using core::control::PidGains;
using core::sync::DoubleBuffer;
using core::sync::Seqlock;

TEST(DoubleBuffer, ConsumeOnlyWhenWritten) {
  DoubleBuffer<PidGains> buf({1.0f, 2.0f, 3.0f});
  PidGains g{};
  EXPECT_FALSE(buf.consume(g));
  buf.write({4.0f, 5.0f, 6.0f});
  ASSERT_TRUE(buf.consume(g));
  EXPECT_FLOAT_EQ(g.kp, 4.0f);
  EXPECT_FALSE(buf.consume(g));  // one write, one consume
}

TEST(DoubleBuffer, LatestWriteWins) {
  DoubleBuffer<PidGains> buf({});
  for (int i = 1; i <= 5; ++i) buf.write({static_cast<float>(i), 0.0f, 0.0f});
  PidGains g{};
  ASSERT_TRUE(buf.consume(g));
  EXPECT_FLOAT_EQ(g.kp, 5.0f);
}

TEST(Seqlock, RoundTripAndSequenceAdvancesByTwo) {
  Seqlock<PidGains> s;
  EXPECT_EQ(s.sequence(), 0u);
  s.write({1.0f, 2.0f, 3.0f});
  EXPECT_EQ(s.sequence(), 2u);  // even: no write in progress
  PidGains out{};
  ASSERT_TRUE(s.read(out));
  EXPECT_FLOAT_EQ(out.ki, 2.0f);
  s.write({7.0f, 8.0f, 9.0f});
  ASSERT_TRUE(s.read(out));
  EXPECT_FLOAT_EQ(out.kd, 9.0f);
}
