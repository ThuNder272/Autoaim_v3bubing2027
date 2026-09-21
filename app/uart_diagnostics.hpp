#ifndef SF2_CPP__APP__UART_DIAGNOSTICS_HPP
#define SF2_CPP__APP__UART_DIAGNOSTICS_HPP

#include <string>
#include <vector>

#include "app/debug_frame_state.hpp"
#include "io/uart_link.hpp"

namespace sf2
{
namespace app
{

void populate_uart_diagnostics(
  DebugFrameState & state, const io::UartLink & uart, bool uart_open);

// pose_lookup_hit must be pose_at(query_time) success (same as ec_feedback_fresh).
void populate_uart_diagnostics_from_stats(
  DebugFrameState & state, const io::UartStats & stats, bool uart_open,
  bool legacy_fresh, bool echo_fresh, bool pose_lookup_hit);

std::string format_uart_stats_line(const DebugFrameState & state);

std::string format_uart_freshness_line(const DebugFrameState & state);

std::vector<std::string> format_uart_osd_lines(const DebugFrameState & state);

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__UART_DIAGNOSTICS_HPP
