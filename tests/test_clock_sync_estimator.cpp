#include "io/clock_sync_estimator.hpp"

#include <cstdint>

#include <gtest/gtest.h>

namespace {

TEST(ClockSyncEstimator, MapsVisionToEcUsingFourTimestampOffset)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);

  ASSERT_TRUE(sync.valid(101100u));
  ASSERT_TRUE(sync.vision_to_ec(200000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(200000u), 203000u);
  EXPECT_DOUBLE_EQ(sync.offset_us(), 3000.0);
  EXPECT_DOUBLE_EQ(sync.round_trip_us(), 1000.0);
}

TEST(ClockSyncEstimator, IgnoresRoundTripsOverTwentyMilliseconds)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 121100u);

  EXPECT_FALSE(sync.valid(121100u));
  EXPECT_FALSE(sync.vision_to_ec(200000u).has_value());
}

TEST(ClockSyncEstimator, UsesMedianOfTheEightLowestDelaySamples)
{
  sf2::io::ClockSyncEstimator sync;
  for (std::uint32_t i = 0; i < 8; ++i) {
    const std::uint32_t t1 = 100000u + i * 10000u;
    sync.add_exchange(t1, t1 + 3500u, t1 + 3600u, t1 + 1100u);
  }
  // A valid but slow outlier must not displace any of the eight lower-delay samples.
  sync.add_exchange(200000u, 209000u, 209100u, 219100u);

  ASSERT_TRUE(sync.valid(219100u));
  EXPECT_DOUBLE_EQ(sync.offset_us(), 3000.0);
  ASSERT_TRUE(sync.vision_to_ec(300000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(300000u), 303000u);
}

TEST(ClockSyncEstimator, HandlesUint32TimestampWrapWithSignedModularDeltas)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(0xFFFFF000u, 0xFFFFFDACu, 0xFFFFFE10u, 0xFFFFF44Cu);

  ASSERT_TRUE(sync.valid(0xFFFFF44Cu));
  ASSERT_TRUE(sync.vision_to_ec(0xFFFFFE00u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(0xFFFFFE00u), 0x000009B8u);
  EXPECT_DOUBLE_EQ(sync.offset_us(), 3000.0);
}

TEST(ClockSyncEstimator, ClearsPriorEpochWhenOffsetJumpsOverFiveMilliseconds)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);
  sync.add_exchange(200000u, 209500u, 209600u, 201100u);

  ASSERT_TRUE(sync.valid(201100u));
  EXPECT_DOUBLE_EQ(sync.offset_us(), 9000.0);
  ASSERT_TRUE(sync.vision_to_ec(300000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(300000u), 309000u);
}

TEST(ClockSyncEstimator, ExpiresMappingAtTwoSecondsWithoutAnAcceptedSample)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);

  EXPECT_TRUE(sync.valid(2101099u));
  EXPECT_FALSE(sync.valid(2101100u));
  EXPECT_FALSE(sync.vision_to_ec(2101100u).has_value());
}

}  // namespace
