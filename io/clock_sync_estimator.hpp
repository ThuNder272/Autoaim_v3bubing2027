#ifndef SF2_CPP__IO__CLOCK_SYNC_ESTIMATOR_HPP
#define SF2_CPP__IO__CLOCK_SYNC_ESTIMATOR_HPP

#include <cstdint>
#include <optional>
#include <vector>

namespace sf2
{
namespace io
{

class ClockSyncEstimator
{
public:
  explicit ClockSyncEstimator(std::size_t minimum_samples = 1)
  : minimum_samples_(minimum_samples)
  {
  }
  void add_exchange(std::uint32_t t1, std::uint32_t t2, std::uint32_t t3, std::uint32_t t4);
  bool valid(std::uint32_t vision_now_us) const;
  bool valid_for(std::uint32_t vision_now_us, std::int64_t minimum_remaining_us) const;
  std::int64_t remaining_validity_us(std::uint32_t vision_now_us) const;
  std::optional<std::uint32_t> vision_to_ec(std::uint32_t vision_time_us) const;
  double offset_us() const;
  double round_trip_us() const;
  std::uint64_t generation() const { return generation_; }

private:
  struct Sample
  {
    double offset_us;
    double round_trip_us;
  };

  std::vector<Sample> candidates_;
  std::optional<double> held_offset_us_;
  std::optional<std::uint32_t> last_accepted_vision_us_;
  std::size_t minimum_samples_ = 1;
  std::uint64_t generation_ = 0;
  void invalidate();

  static double median(std::vector<double> values);
  std::vector<Sample> best_samples() const;
};

}  // namespace io
}  // namespace sf2

#endif  // SF2_CPP__IO__CLOCK_SYNC_ESTIMATOR_HPP
