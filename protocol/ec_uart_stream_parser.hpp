#ifndef SF2_CPP__PROTOCOL__EC_UART_STREAM_PARSER_HPP
#define SF2_CPP__PROTOCOL__EC_UART_STREAM_PARSER_HPP

#include <cstddef>
#include <cstdint>
#include <span>
#include <variant>
#include <vector>

#include "protocol/ec_uart_protocol.hpp"

namespace sf2
{
namespace protocol
{

using ParsedEcFrame = std::variant<LegacyFeedbackPacket, LatencyEchoPacket, DebugTelemetryPacket>;

struct ParserStats
{
  std::size_t noise_bytes = 0;
  std::size_t legacy_valid_frames = 0;
  std::size_t legacy_invalid_frames = 0;
  std::size_t latency_valid_frames = 0;
  std::size_t latency_invalid_frames = 0;
  std::size_t debug_valid_frames = 0;
  std::size_t debug_invalid_frames = 0;
  std::size_t buffered_bytes = 0;
};

class EcUartStreamParser
{
public:
  static constexpr std::size_t kMaxBufferSize = 4096;

  void append(std::span<const std::uint8_t> bytes);
  std::vector<ParsedEcFrame> take_frames();
  ParserStats stats() const;

private:
  void trim_buffer_to_limit();
  bool find_next_sof(std::size_t & offset) const;
  void discard_noise_prefix(std::size_t sof_offset);

  std::vector<std::uint8_t> buffer_;
  ParserStats stats_;
};

}  // namespace protocol
}  // namespace sf2

#endif  // SF2_CPP__PROTOCOL__EC_UART_STREAM_PARSER_HPP
