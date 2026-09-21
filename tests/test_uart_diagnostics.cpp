#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "app/debug_frame_state.hpp"
#include "app/frame_trace.hpp"
#include "app/uart_diagnostics.hpp"
#include "io/uart_link.hpp"

namespace sf2::app
{
namespace
{

std::vector<std::string> split_csv_line(const std::string & line)
{
  std::vector<std::string> columns;
  std::string field;
  std::istringstream stream(line);
  while (std::getline(stream, field, ',')) {
    columns.push_back(field);
  }
  return columns;
}

std::vector<std::string> extract_uart_header_columns(const std::string & header)
{
  const auto all = split_csv_line(header);
  const auto expected = FrameTrace::uart_trace_column_names();
  const auto start = std::find(all.begin(), all.end(), expected.front());
  if (start == all.end()) {
    return {};
  }
  const auto offset = static_cast<std::size_t>(start - all.begin());
  std::vector<std::string> uart_columns;
  uart_columns.reserve(expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    if (offset + i >= all.size()) {
      return {};
    }
    uart_columns.push_back(all[offset + i]);
  }
  return uart_columns;
}

FrameTrace make_sample_uart_trace()
{
  FrameTrace trace;
  trace.uart_open = true;
  trace.uart_legacy_fresh = true;
  trace.uart_echo_fresh = false;
  trace.uart_pose_fresh = true;
  trace.uart_tx_ok = 1;
  trace.uart_tx_simulated = 2;
  trace.uart_tx_dropped_closed = 3;
  trace.uart_tx_short = 0;
  trace.uart_rx_bytes = 100;
  trace.uart_legacy_ok = 10;
  trace.uart_legacy_invalid = 1;
  trace.uart_echo_ok = 5;
  trace.uart_echo_invalid = 2;
  trace.uart_echo_duplicate = 4;
  trace.uart_echo_out_of_window = 5;
  trace.uart_noise_bytes = 0;
  trace.uart_buffered_bytes = 6;
  trace.uart_read_errors = 0;
  trace.uart_read_available_errors = 0;
  trace.uart_read_data_errors = 0;
  trace.uart_write_errors = 0;
  trace.uart_open_errors = 0;
  trace.transport_latency_ms = 3.5;
  trace.uart_last_error = "none";
  return trace;
}

TEST(UartDiagnosticsFormatter, StatsLineSeparatesLegacyAndEchoInvalid)
{
  DebugFrameState state;
  state.uart_open = true;
  state.uart_tx_ok = 42;
  state.uart_tx_simulated = 8;
  state.uart_tx_dropped_closed = 9;
  state.uart_tx_short = 1;
  state.uart_rx_bytes = 9000;
  state.uart_legacy_ok = 10;
  state.uart_legacy_invalid = 2;
  state.uart_echo_ok = 5;
  state.uart_echo_invalid = 3;
  state.uart_echo_duplicate = 6;
  state.uart_echo_out_of_window = 7;
  state.uart_noise_bytes = 3;
  state.uart_buffered_bytes = 4;
  state.uart_read_errors = 4;
  state.uart_write_errors = 1;
  state.uart_open_errors = 0;

  const auto line = format_uart_stats_line(state);
  EXPECT_NE(line.find("leg=10/2"), std::string::npos);
  EXPECT_NE(line.find("echo=5/3"), std::string::npos);
  EXPECT_NE(line.find("echo_dup=6"), std::string::npos);
  EXPECT_NE(line.find("echo_oow=7"), std::string::npos);
  EXPECT_NE(line.find("tx_sim=8"), std::string::npos);
  EXPECT_NE(line.find("tx_drop_closed=9"), std::string::npos);
  EXPECT_NE(line.find("buffered=4"), std::string::npos);
  EXPECT_EQ(line.find("leg=10/5"), std::string::npos);
  EXPECT_NE(line.find("wr_err=1"), std::string::npos);
  EXPECT_NE(line.find("open_err=0"), std::string::npos);
  EXPECT_NE(line.find("rd_err=4"), std::string::npos);
}

TEST(UartDiagnosticsFormatter, ReadErrorsUseTotalNotSummedBreakdown)
{
  DebugFrameState state;
  state.uart_read_errors = 7;
  state.uart_read_available_errors = 2;
  state.uart_read_data_errors = 5;

  const auto line = format_uart_stats_line(state);
  EXPECT_NE(line.find("rd_err=7"), std::string::npos);
  EXPECT_NE(line.find("rd_av=2"), std::string::npos);
  EXPECT_NE(line.find("rd_data=5"), std::string::npos);
  EXPECT_EQ(line.find("rd_err=12"), std::string::npos);
}

TEST(UartDiagnosticsFormatter, FreshnessLineSeparatesLegacyEchoAndPose)
{
  DebugFrameState state;
  state.uart_legacy_fresh = true;
  state.uart_echo_fresh = false;
  state.uart_pose_fresh = true;
  state.feedback_valid = true;
  state.transport_latency_ms = 6.25;
  state.uart_last_error = "write:short write";

  const auto line = format_uart_freshness_line(state);
  EXPECT_NE(line.find("legacy_fresh=1"), std::string::npos);
  EXPECT_NE(line.find("echo_fresh=0"), std::string::npos);
  EXPECT_NE(line.find("pose_fresh=1"), std::string::npos);
  EXPECT_NE(line.find("lat=6.25ms"), std::string::npos);
  EXPECT_NE(line.find("err=write:short write"), std::string::npos);
}

TEST(UartDiagnosticsFormatter, LastErrorUsesUnifiedKindPrefix)
{
  io::UartStats stats;
  stats.last_error_kind = "open";
  stats.last_error_message = "Permission denied";

  DebugFrameState state;
  populate_uart_diagnostics_from_stats(state, stats, true, true, true, true);
  EXPECT_EQ(state.uart_last_error, "open:Permission denied");
}

TEST(PopulateUartDiagnostics, PoseFreshUsesEcFeedbackFreshLookupHit)
{
  io::UartStats stats;
  DebugFrameState state;
  state.ec_feedback_fresh = false;
  populate_uart_diagnostics_from_stats(state, stats, true, true, true, state.ec_feedback_fresh);
  EXPECT_FALSE(state.uart_pose_fresh);

  state.ec_feedback_fresh = true;
  populate_uart_diagnostics_from_stats(state, stats, true, true, true, state.ec_feedback_fresh);
  EXPECT_TRUE(state.uart_pose_fresh);
}

TEST(UartTraceColumns, SharedHeaderAndRowColumnCount)
{
  const auto columns = FrameTrace::uart_trace_column_names();
  ASSERT_EQ(columns.size(), 24u);
  EXPECT_NE(std::find(columns.begin(), columns.end(), "uart_tx_simulated"), columns.end());
  EXPECT_NE(std::find(columns.begin(), columns.end(), "uart_tx_dropped_closed"), columns.end());
  EXPECT_NE(
    std::find(columns.begin(), columns.end(), "uart_duplicate_latency_echoes"), columns.end());
  EXPECT_NE(
    std::find(columns.begin(), columns.end(), "uart_out_of_window_latency_echoes"), columns.end());
  EXPECT_NE(std::find(columns.begin(), columns.end(), "uart_buffered_bytes"), columns.end());

  std::ostringstream row;
  FrameTrace::append_uart_trace_row(row, make_sample_uart_trace());
  auto row_fields = split_csv_line(row.str());
  while (!row_fields.empty() && row_fields.back().empty()) {
    row_fields.pop_back();
  }
  EXPECT_EQ(row_fields.size(), columns.size());
}

TEST(UartTraceWriter, RealWriteHeaderRowUartBlockMatchesSharedColumns)
{
  const auto temp_root =
    std::filesystem::temp_directory_path() / "sf2_uart_trace_test";
  std::filesystem::remove_all(temp_root);
  std::filesystem::create_directories(temp_root);

  const auto config_path = (temp_root / "trace.yaml").string();
  const auto output_path = (temp_root / "out.csv").string();
  {
    std::ofstream config(config_path);
    config << "trace:\n"
           << "  enabled: true\n"
           << "  flush_interval: 1\n"
           << "  output_path: " << output_path << '\n';
  }

  FrameTraceWriter writer(config_path);
  ASSERT_TRUE(writer.enabled());

  FrameTrace trace = make_sample_uart_trace();
  trace.frame_id = 7;
  writer.write(trace);
  writer.flush();

  std::ifstream csv(output_path);
  ASSERT_TRUE(csv.is_open());
  std::string header;
  std::string row;
  ASSERT_TRUE(std::getline(csv, header));
  ASSERT_TRUE(std::getline(csv, row));

  const auto expected = FrameTrace::uart_trace_column_names();
  const auto header_uart = extract_uart_header_columns(header);
  ASSERT_EQ(header_uart.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(header_uart[i], expected[i]) << "header column " << i;
  }

  std::ostringstream shared_row;
  FrameTrace::append_uart_trace_row(shared_row, trace);
  auto shared_fields = split_csv_line(shared_row.str());
  while (!shared_fields.empty() && shared_fields.back().empty()) {
    shared_fields.pop_back();
  }
  EXPECT_EQ(shared_fields.size(), expected.size());

  std::filesystem::remove_all(temp_root);
}

}  // namespace
}  // namespace sf2::app
