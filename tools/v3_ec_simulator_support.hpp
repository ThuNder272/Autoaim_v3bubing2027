#ifndef SF2_TOOLS_V3_EC_SIMULATOR_SUPPORT_HPP
#define SF2_TOOLS_V3_EC_SIMULATOR_SUPPORT_HPP

#include <cstdint>
#include <limits>

namespace sf2::tools
{

constexpr std::int32_t v3_ec_modular_time_delta(
  std::uint32_t later, std::uint32_t earlier)
{
  const std::uint32_t raw = later - earlier;
  return raw <= static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()) ?
    static_cast<std::int32_t>(raw) :
    -1 - static_cast<std::int32_t>(
      std::numeric_limits<std::uint32_t>::max() - raw);
}

constexpr std::uint32_t v3_ec_sync_send_time(
  std::uint32_t receive_time, std::uint32_t sampled_send_time)
{
  return v3_ec_modular_time_delta(sampled_send_time, receive_time) >= 0 ?
    sampled_send_time : receive_time;
}

}  // namespace sf2::tools

#endif  // SF2_TOOLS_V3_EC_SIMULATOR_SUPPORT_HPP
