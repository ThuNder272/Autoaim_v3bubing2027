#include "protocol/ec_uart_stream_parser.hpp"

#include <algorithm>

namespace sf2
{
namespace protocol
{
namespace
{

constexpr std::size_t kLegacyPacketSize = 8;
constexpr std::size_t kLatencyPacketSize = 16;
constexpr std::uint8_t kLegacySof = 0xAA;
constexpr std::uint8_t kLatencySof = 0xAC;
constexpr std::uint8_t kDebugSof = 0xAD;
constexpr std::uint8_t kDebugVersion = 0x02;
constexpr std::size_t kDebugMinLength = 58;
constexpr std::size_t kDebugMaxLength = 128;

bool is_sof(std::uint8_t byte)
{
  return byte == kLegacySof || byte == kLatencySof || byte == kDebugSof;
}

}  // namespace

void EcUartStreamParser::append(std::span<const std::uint8_t> bytes)
{
  buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
  trim_buffer_to_limit();
  stats_.buffered_bytes = buffer_.size();
}

std::vector<ParsedEcFrame> EcUartStreamParser::take_frames()
{
  std::vector<ParsedEcFrame> frames;

  while (!buffer_.empty()) {
    std::size_t sof_offset = 0;
    if (!find_next_sof(sof_offset)) {
      stats_.noise_bytes += buffer_.size();
      buffer_.clear();
      break;
    }

    discard_noise_prefix(sof_offset);

    if (buffer_.empty()) {
      break;
    }

    const auto sof = buffer_.front();
    if (sof == kLegacySof) {
      if (buffer_.size() < kLegacyPacketSize) {
        break;
      }

      const auto candidate = std::span<const std::uint8_t>(buffer_.data(), kLegacyPacketSize);
      if (const auto packet = parse_legacy_feedback_packet(candidate)) {
        frames.push_back(*packet);
        ++stats_.legacy_valid_frames;
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(kLegacyPacketSize));
        continue;
      }

      ++stats_.legacy_invalid_frames;
      ++stats_.noise_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }

    if (sof == kLatencySof) {
      if (buffer_.size() < kLatencyPacketSize) {
        // A trailing 0xAC is retained as a possible RX-B start. Until enough bytes
        // arrive to validate it, any following frame in the buffer is intentionally
        // blocked rather than scanning through a potentially valid RX-B payload.
        break;
      }

      const auto candidate = std::span<const std::uint8_t>(buffer_.data(), kLatencyPacketSize);
      if (const auto packet = parse_latency_echo_packet(candidate)) {
        frames.push_back(*packet);
        ++stats_.latency_valid_frames;
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(kLatencyPacketSize));
        continue;
      }

      ++stats_.latency_invalid_frames;
      ++stats_.noise_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }

    if (sof == kDebugSof) {
      if (buffer_.size() < 3) {
        break;
      }
      const auto version = buffer_[1];
      const auto length = static_cast<std::size_t>(buffer_[2]);
      if (version != kDebugVersion || length < kDebugMinLength || length > kDebugMaxLength) {
        ++stats_.debug_invalid_frames;
        ++stats_.noise_bytes;
        buffer_.erase(buffer_.begin());
        continue;
      }
      if (buffer_.size() < length) {
        break;
      }
      const auto candidate = std::span<const std::uint8_t>(buffer_.data(), length);
      if (const auto packet = parse_debug_telemetry_packet(candidate)) {
        frames.push_back(*packet);
        ++stats_.debug_valid_frames;
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(length));
        continue;
      }
      ++stats_.debug_invalid_frames;
      ++stats_.noise_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }
  }

  stats_.buffered_bytes = buffer_.size();
  return frames;
}

ParserStats EcUartStreamParser::stats() const
{
  return stats_;
}

void EcUartStreamParser::trim_buffer_to_limit()
{
  if (buffer_.size() <= kMaxBufferSize) {
    return;
  }

  const auto overflow = buffer_.size() - kMaxBufferSize;
  stats_.noise_bytes += overflow;
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(overflow));
}

bool EcUartStreamParser::find_next_sof(std::size_t & offset) const
{
  const auto it = std::find_if(buffer_.begin(), buffer_.end(), is_sof);
  if (it == buffer_.end()) {
    return false;
  }
  offset = static_cast<std::size_t>(std::distance(buffer_.begin(), it));
  return true;
}

void EcUartStreamParser::discard_noise_prefix(std::size_t sof_offset)
{
  if (sof_offset == 0) {
    return;
  }
  stats_.noise_bytes += sof_offset;
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(sof_offset));
}

}  // namespace protocol
}  // namespace sf2
