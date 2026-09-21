#include "app/uart_diagnostics.hpp"

#include <iomanip>
#include <sstream>

namespace sf2
{
namespace app
{

static std::string format_last_error(const io::UartStats & stats)
{
  if (stats.last_error_kind.empty() && stats.last_error_message.empty()) {
    return "";
  }
  if (stats.last_error_kind.empty()) {
    return stats.last_error_message;
  }
  return stats.last_error_kind + ':' + stats.last_error_message;
}

void populate_uart_diagnostics_from_stats(
  DebugFrameState & state, const io::UartStats & stats, const bool uart_open,
  const bool legacy_fresh, const bool echo_fresh, const bool pose_lookup_hit)
{
  state.uart_open = uart_open;
  state.uart_legacy_fresh = legacy_fresh;
  state.uart_echo_fresh = echo_fresh;
  state.uart_pose_fresh = pose_lookup_hit;
  state.uart_tx_ok = stats.tx_packets;
  state.uart_tx_simulated = stats.tx_simulated;
  state.uart_tx_dropped_closed = stats.tx_dropped_closed;
  state.uart_tx_short = stats.short_writes;
  state.uart_rx_bytes = stats.rx_bytes;
  state.uart_legacy_ok = stats.legacy_valid_frames;
  state.uart_legacy_invalid = stats.legacy_invalid_frames;
  state.uart_echo_ok = stats.latency_valid_frames;
  state.uart_echo_invalid = stats.latency_invalid_frames;
  state.uart_echo_duplicate = stats.duplicate_latency_echoes;
  state.uart_echo_out_of_window = stats.out_of_window_latency_echoes;
  state.uart_noise_bytes = stats.noise_bytes;
  state.uart_buffered_bytes = stats.buffered_bytes;
  state.uart_read_errors = stats.read_errors;
  state.uart_read_available_errors = stats.available_errors;
  state.uart_read_data_errors = stats.data_read_errors;
  state.uart_write_errors = stats.write_errors;
  state.uart_open_errors = stats.open_errors;
  state.uart_last_error = format_last_error(stats);
}

void populate_uart_diagnostics(
  DebugFrameState & state, const io::UartLink & uart, const bool uart_open)
{
  populate_uart_diagnostics_from_stats(
    state, uart.stats(), uart_open, uart.legacy_feedback_fresh(),
    uart.latency_echo_fresh(), state.ec_feedback_fresh);
}

std::string format_uart_stats_line(const DebugFrameState & state)
{
  std::ostringstream oss;
  oss << "uart open=" << (state.uart_open ? 1 : 0)
      << " tx_ok=" << state.uart_tx_ok
      << " tx_sim=" << state.uart_tx_simulated
      << " tx_drop_closed=" << state.uart_tx_dropped_closed
      << " tx_short=" << state.uart_tx_short
      << " rx=" << state.uart_rx_bytes
      << " leg=" << state.uart_legacy_ok << '/' << state.uart_legacy_invalid
      << " echo=" << state.uart_echo_ok << '/' << state.uart_echo_invalid
      << " echo_dup=" << state.uart_echo_duplicate
      << " echo_oow=" << state.uart_echo_out_of_window
      << " noise=" << state.uart_noise_bytes
      << " buffered=" << state.uart_buffered_bytes
      << " rd_err=" << state.uart_read_errors
      << " rd_av=" << state.uart_read_available_errors
      << " rd_data=" << state.uart_read_data_errors
      << " wr_err=" << state.uart_write_errors
      << " open_err=" << state.uart_open_errors;
  return oss.str();
}

std::string format_uart_freshness_line(const DebugFrameState & state)
{
  std::ostringstream oss;
  oss << "legacy_fresh=" << (state.uart_legacy_fresh ? 1 : 0)
      << " echo_fresh=" << (state.uart_echo_fresh ? 1 : 0)
      << " pose_fresh=" << (state.uart_pose_fresh ? 1 : 0)
      << " fb_valid=" << (state.feedback_valid ? 1 : 0)
      << " mode=" << static_cast<int>(state.feedback_mode)
      << " shoot=" << (state.feedback_shoot ? 1 : 0);
  if (state.transport_latency_ms >= 0.0) {
    oss << " lat=" << std::fixed << std::setprecision(2) << state.transport_latency_ms << "ms";
  } else {
    oss << " lat=-";
  }
  if (!state.uart_last_error.empty()) {
    oss << " err=" << state.uart_last_error;
  }
  return oss.str();
}

std::vector<std::string> format_uart_osd_lines(const DebugFrameState & state)
{
  std::vector<std::string> lines;
  lines.push_back(format_uart_stats_line(state));
  lines.push_back(format_uart_freshness_line(state));
  {
    std::ostringstream oss;
    oss << "fb_yaw=" << std::fixed << std::setprecision(2) << state.feedback_yaw_deg
        << " fb_pitch=" << state.feedback_pitch_deg
        << " fb_rate=(" << std::setprecision(1) << state.feedback_yaw_rate_dps
        << "," << state.feedback_pitch_rate_dps << ")"
        << " uart_ms=" << std::setprecision(3) << state.uart_send_ms;
    lines.push_back(oss.str());
  }
  return lines;
}

}  // namespace app
}  // namespace sf2
