#include "io/clock_sync_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sf2
{
namespace io
{
namespace
{

constexpr std::int64_t kMaxRoundTripUs = 20000;
constexpr double kMaxOffsetJumpUs = 5000.0;
constexpr std::int64_t kExpiryUs = 2000000;
constexpr std::size_t kBestSampleCount = 8;
constexpr std::size_t kCandidateWindowSize = 32;

std::int64_t modular_delta(std::uint32_t later, std::uint32_t earlier)
{
  const std::uint32_t raw = later - earlier;
  if (raw <= static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())) {
    return static_cast<std::int64_t>(raw);
  }
  return static_cast<std::int64_t>(raw) - (static_cast<std::int64_t>(1) << 32);
}

}  // namespace

double ClockSyncEstimator::median(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  return values.size() % 2 == 0 ? (values[middle - 1] + values[middle]) / 2.0 : values[middle];
}

void ClockSyncEstimator::add_exchange(
  std::uint32_t t1, std::uint32_t t2, std::uint32_t t3, std::uint32_t t4)
{
  const std::int64_t round_trip = modular_delta(t4, t1) - modular_delta(t3, t2);
  if (round_trip < 0 || round_trip > kMaxRoundTripUs) {
    invalidate();
    return;
  }
  const double offset = (static_cast<double>(modular_delta(t2, t1))
                         + static_cast<double>(modular_delta(t3, t4)))
                        / 2.0;
  if (last_accepted_vision_us_.has_value()
      && modular_delta(t4, *last_accepted_vision_us_) >= kExpiryUs) {
    invalidate();
  }
  // After an anomaly require three fresh, mutually consistent low-RTT
  // exchanges. The anomalous jump may seed recovery but cannot restore lock.
  const auto jump_limit = candidates_.size() < minimum_samples_ ? 1000.0 : kMaxOffsetJumpUs;
  if (!candidates_.empty() && std::abs(offset - offset_us()) > jump_limit) {
    invalidate();
  }
  candidates_.push_back(Sample{offset, static_cast<double>(round_trip)});
  if (candidates_.size() > kCandidateWindowSize) {
    candidates_.erase(candidates_.begin());
  }
  last_accepted_vision_us_ = t4;
}

void ClockSyncEstimator::invalidate()
{
  if (!candidates_.empty()) {
    held_offset_us_ = offset_us();
  }
  candidates_.clear();
  last_accepted_vision_us_.reset();
  minimum_samples_ = 3;
  ++generation_;
}

bool ClockSyncEstimator::valid(std::uint32_t vision_now_us) const
{
  return remaining_validity_us(vision_now_us) > 0;
}

bool ClockSyncEstimator::valid_for(
  const std::uint32_t vision_now_us, const std::int64_t minimum_remaining_us) const
{
  return remaining_validity_us(vision_now_us) > minimum_remaining_us;
}

std::int64_t ClockSyncEstimator::remaining_validity_us(
  const std::uint32_t vision_now_us) const
{
  if (candidates_.size() < minimum_samples_ || !last_accepted_vision_us_) {
    return 0;
  }
  const auto age = modular_delta(vision_now_us, *last_accepted_vision_us_);
  if (age < 0 || age >= kExpiryUs) {
    return 0;
  }
  return kExpiryUs - age;
}

std::optional<std::uint32_t> ClockSyncEstimator::vision_to_ec(std::uint32_t vision_time_us) const
{
  std::optional<double> offset;
  if (candidates_.size() >= minimum_samples_) {
    offset = offset_us();
  } else if (held_offset_us_) {
    offset = *held_offset_us_;
  }
  if (!offset) {
    return std::nullopt;
  }
  const auto rounded_offset = std::llround(*offset);
  return static_cast<std::uint32_t>(
    static_cast<std::uint64_t>(vision_time_us) + static_cast<std::uint64_t>(rounded_offset));
}

double ClockSyncEstimator::offset_us() const
{
  const auto samples = best_samples();
  if (samples.empty()) {
    return 0.0;
  }
  std::vector<double> offsets;
  offsets.reserve(samples.size());
  for (const auto & sample : samples) {
    offsets.push_back(sample.offset_us);
  }
  return median(std::move(offsets));
}

double ClockSyncEstimator::round_trip_us() const
{
  const auto samples = best_samples();
  if (samples.empty()) {
    return 0.0;
  }
  std::vector<double> round_trips;
  round_trips.reserve(samples.size());
  for (const auto & sample : samples) {
    round_trips.push_back(sample.round_trip_us);
  }
  return median(std::move(round_trips));
}

std::vector<ClockSyncEstimator::Sample> ClockSyncEstimator::best_samples() const
{
  auto samples = candidates_;
  std::sort(samples.begin(), samples.end(), [](const Sample & left, const Sample & right) {
    return left.round_trip_us < right.round_trip_us;
  });
  if (samples.size() > kBestSampleCount) {
    samples.resize(kBestSampleCount);
  }
  return samples;
}

}  // namespace io
}  // namespace sf2
