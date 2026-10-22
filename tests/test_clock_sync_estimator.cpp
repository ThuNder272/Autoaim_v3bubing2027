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

TEST(ClockSyncEstimator, MapsImageCapturedBeforeSyncResponseArrives)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);

  // The response becomes available at 101100 us, but this image was captured at 99000 us.
  ASSERT_TRUE(sync.valid(101100u));
  ASSERT_TRUE(sync.vision_to_ec(99000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(99000u), 102000u);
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

TEST(ClockSyncEstimator, RollingCandidateWindowEventuallyReplacesOldLowDelaySamples)
{
  sf2::io::ClockSyncEstimator sync;
  for (std::uint32_t i = 0; i < 8; ++i) {
    const std::uint32_t t1 = 100000u + i * 10000u;
    // Offset +3000 us; RTT 100 us.
    sync.add_exchange(t1, t1 + 3050u, t1 + 3070u, t1 + 120u);
  }
  for (std::uint32_t i = 0; i < 32; ++i) {
    const std::uint32_t t1 = 200000u + i * 10000u;
    // Offset +4000 us; RTT 1000 us. Each change is below the jump threshold.
    sync.add_exchange(t1, t1 + 4500u, t1 + 4600u, t1 + 1100u);
  }

  ASSERT_TRUE(sync.valid(511100u));
  EXPECT_DOUBLE_EQ(sync.offset_us(), 4000.0);
  ASSERT_TRUE(sync.vision_to_ec(600000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(600000u), 604000u);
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

TEST(ClockSyncEstimator, OffsetJumpInvalidatesUntilThreeConsistentNewExchanges)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);
  sync.add_exchange(200000u, 209500u, 209600u, 201100u);

  EXPECT_FALSE(sync.valid(201100u));
  // The lock is gone, but the last accepted offset still converts the reference time.
  ASSERT_TRUE(sync.vision_to_ec(300000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(300000u), 303000u);
  sync.add_exchange(300000u, 309500u, 309600u, 301100u);
  EXPECT_FALSE(sync.valid(301100u));
  sync.add_exchange(400000u, 409500u, 409600u, 401100u);
  ASSERT_TRUE(sync.valid(401100u));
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
  // Freshness is a caller-time decision; retained estimates may map delayed samples.
  ASSERT_TRUE(sync.vision_to_ec(2101100u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(2101100u), 2104100u);
}

TEST(ClockSyncEstimator, NewExchangeAfterExpiryDoesNotReuseOldEpochSamples)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);
  ASSERT_TRUE(sync.valid(101100u));
  EXPECT_FALSE(sync.valid(2101100u));

  // More than two seconds after the first response, with a modest (+1000 us) offset change.
  sync.add_exchange(2200000u, 2204500u, 2204600u, 2201100u);

  EXPECT_FALSE(sync.valid(2201100u));
  sync.add_exchange(2300000u, 2304500u, 2304600u, 2301100u);
  EXPECT_FALSE(sync.valid(2301100u));
  sync.add_exchange(2400000u, 2404500u, 2404600u, 2401100u);
  ASSERT_TRUE(sync.valid(2401100u));
  EXPECT_DOUBLE_EQ(sync.offset_us(), 4000.0);
  ASSERT_TRUE(sync.vision_to_ec(2300000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(2300000u), 2304000u);
}

TEST(ClockSyncEstimator, HighRttRevokesAnExistingLockAndRequiresFreshSamples)
{
  sf2::io::ClockSyncEstimator sync;
  sync.add_exchange(100000u, 103500u, 103600u, 101100u);
  ASSERT_TRUE(sync.valid(101100u));
  sync.add_exchange(200000u, 213500u, 213600u, 221100u);
  EXPECT_FALSE(sync.valid(221100u));
  ASSERT_TRUE(sync.vision_to_ec(300000u).has_value());
  EXPECT_EQ(*sync.vision_to_ec(300000u), 303000u);
  for (std::uint32_t i = 0; i < 3; ++i) {
    const auto t = 300000u + i * 100000u;
    sync.add_exchange(t, t + 3500u, t + 3600u, t + 1100u);
    EXPECT_EQ(sync.valid(t + 1100u), i == 2);
  }
}

}  // namespace
