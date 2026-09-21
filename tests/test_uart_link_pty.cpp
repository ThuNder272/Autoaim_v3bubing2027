#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

#include <array>
#include <barrier>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "io/uart_link.hpp"

namespace
{

using namespace std::chrono_literals;
using sf2::io::UartLink;
using sf2::protocol::AimPacketCommand;

std::uint32_t wall_time_ms()
{
  return static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
}

template<typename Predicate>
bool wait_until(Predicate predicate, std::chrono::milliseconds timeout = 500ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(2ms);
  }
  return predicate();
}

std::vector<std::uint8_t> read_exact(int fd, std::size_t size)
{
  std::vector<std::uint8_t> bytes(size);
  std::size_t offset = 0;
  const auto deadline = std::chrono::steady_clock::now() + 500ms;
  while (offset < size && std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    if (::poll(&descriptor, 1, 20) <= 0) {
      continue;
    }
    const auto count = ::read(fd, bytes.data() + offset, size - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
    }
  }
  bytes.resize(offset);
  return bytes;
}

void write_all(int fd, std::span<const std::uint8_t> bytes)
{
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const auto count = ::write(fd, bytes.data() + offset, bytes.size() - offset);
    if (count <= 0) {
      throw std::runtime_error("PTY write failed");
    }
    offset += static_cast<std::size_t>(count);
  }
}

std::array<std::uint8_t, 16> latency_echo(
  std::uint32_t timestamp_ms, std::int16_t qw_raw = 0, std::uint8_t flags = 0)
{
  const auto qw = static_cast<std::uint16_t>(qw_raw);
  return {
    0xAC, 0x01,
    static_cast<std::uint8_t>(timestamp_ms & 0xFF),
    static_cast<std::uint8_t>((timestamp_ms >> 8) & 0xFF),
    static_cast<std::uint8_t>((timestamp_ms >> 16) & 0xFF),
    static_cast<std::uint8_t>((timestamp_ms >> 24) & 0xFF),
    0, 0, 0, 0, 0, 0,
    static_cast<std::uint8_t>(qw & 0xFF), static_cast<std::uint8_t>((qw >> 8) & 0xFF),
    flags, 0xCA};
}

class UartLinkPtyTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char slave_name[128]{};
    ASSERT_EQ(::openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr), 0);

    const auto suffix = std::to_string(::getpid()) + "-" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    config_path_ = std::filesystem::temp_directory_path() / ("sf2-uart-" + suffix + ".yaml");
    port_path_ = std::filesystem::temp_directory_path() / ("sf2-uart-port-" + suffix);
    ASSERT_NO_THROW(std::filesystem::create_symlink(slave_name, port_path_));
    std::ofstream config(config_path_);
    ASSERT_TRUE(config.is_open());
    config
      << "serial:\n"
      << "  port: \"" << port_path_.string() << "\"\n"
      << "  baud: 115200\n"
      << "  send_rate_hz: 1\n"
      << "  angle_scale: 100\n"
      << "  simulate_feedback: false\n"
      << "  tx_invert_yaw: false\n"
      << "  tx_invert_pitch: false\n"
      << "  rx_invert_yaw: false\n"
      << "  rx_invert_pitch: false\n"
      << "  pose_invert_pitch: true\n"
      << "  feedback_timeout_ms: 200\n"
      << "  pose_timeout_ms: 200\n"
      << "  pose_max_lookup_gap_ms: 12\n"
      << "  pose_transport_delay_ms: 40\n"
      << "  fixed_bullet_speed: 27\n";
    config.close();

    link_ = std::make_unique<UartLink>(config_path_.string());
    ASSERT_TRUE(wait_until([&] { return link_->is_open(); }));
  }

  void TearDown() override
  {
    link_.reset();
    if (master_fd_ >= 0) {
      ::close(master_fd_);
    }
    if (slave_fd_ >= 0) {
      ::close(slave_fd_);
    }
    std::error_code error;
    std::filesystem::remove(config_path_, error);
    std::filesystem::remove(port_path_, error);
  }

  void replace_pty()
  {
    ASSERT_GE(master_fd_, 0);
    ASSERT_GE(slave_fd_, 0);
    ASSERT_EQ(::close(master_fd_), 0);
    ASSERT_EQ(::close(slave_fd_), 0);
    master_fd_ = -1;
    slave_fd_ = -1;

    char slave_name[128]{};
    ASSERT_EQ(::openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr), 0);
    std::error_code error;
    ASSERT_TRUE(std::filesystem::remove(port_path_, error));
    ASSERT_FALSE(error);
    ASSERT_NO_THROW(std::filesystem::create_symlink(slave_name, port_path_));
  }

  int master_fd_ = -1;
  int slave_fd_ = -1;
  std::filesystem::path config_path_;
  std::filesystem::path port_path_;
  std::unique_ptr<UartLink> link_;
};

std::filesystem::path write_standalone_config(
  const std::string & suffix, const std::string & port, bool simulate_feedback)
{
  const auto path =
    std::filesystem::temp_directory_path() / ("sf2-uart-standalone-" + suffix + ".yaml");
  std::ofstream config(path);
  config
    << "serial:\n"
    << "  port: \"" << port << "\"\n"
    << "  baud: 115200\n"
    << "  send_rate_hz: 0\n"
    << "  angle_scale: 100\n"
    << "  simulate_feedback: " << (simulate_feedback ? "true" : "false") << "\n"
    << "  tx_invert_yaw: false\n"
    << "  tx_invert_pitch: false\n"
    << "  rx_invert_yaw: false\n"
    << "  rx_invert_pitch: false\n"
    << "  feedback_timeout_ms: 200\n"
    << "  fixed_bullet_speed: 27\n";
  config.close();
  return path;
}

TEST(UartLinkStatsTest, SimulatedSendDoesNotCountAsPhysicalTransmit)
{
  const auto config_path = write_standalone_config(
    std::to_string(::getpid()) + "-sim", "/dev/does-not-matter", true);
  {
    UartLink link(config_path.string());
    AimPacketCommand command;
    command.has_target = true;
    link.send(command);
    const auto stats = link.stats();
    EXPECT_EQ(stats.tx_simulated, 1u);
    EXPECT_EQ(stats.tx_packets, 0u);
    EXPECT_EQ(stats.tx_bytes, 0u);
    const auto pose = link.pose_at(std::chrono::steady_clock::now());
    ASSERT_TRUE(pose.has_value());
    EXPECT_EQ(pose->source, "simulate");
    EXPECT_NEAR(pose->yaw_deg, 0.0, 1e-9);
    EXPECT_NEAR(pose->pitch_deg, 0.0, 1e-9);
  }
  std::filesystem::remove(config_path);
}

TEST(UartLinkStatsTest, SendWhilePortClosedCountsDroppedPacket)
{
  const auto config_path = write_standalone_config(
    std::to_string(::getpid()) + "-closed", "/dev/sf2-definitely-missing", false);
  {
    UartLink link(config_path.string());
    ASSERT_FALSE(link.is_open());
    AimPacketCommand command;
    command.has_target = true;
    link.send(command);
    EXPECT_EQ(link.stats().tx_dropped_closed, 1u);
  }
  std::filesystem::remove(config_path);
}

TEST_F(UartLinkPtyTest, SendsStrict16BytePacketWithWallClockTimestamp)
{
  AimPacketCommand command;
  command.has_target = true;
  command.fire = true;
  command.yaw_deg = 1.23;
  command.pitch_deg = -2.34;
  command.armor_x = 320;
  command.armor_y = 240;
  command.tx_timestamp_ms = 0xDEADBEEFu;

  const auto before_ms = wall_time_ms();
  link_->send(command);
  const auto packet = read_exact(master_fd_, 16);
  const auto after_ms = wall_time_ms();

  ASSERT_EQ(packet.size(), 16u);
  EXPECT_EQ(packet.front(), 0x43);
  EXPECT_EQ(packet.back(), 0xFF);
  EXPECT_EQ(packet[1], 1);
  EXPECT_EQ(packet[2], 1);
  EXPECT_EQ(static_cast<std::int16_t>(packet[3] | (packet[4] << 8)), 123);
  EXPECT_EQ(static_cast<std::int16_t>(packet[5] | (packet[6] << 8)), -234);
  EXPECT_EQ(static_cast<std::uint16_t>(packet[7] | (packet[8] << 8)), 320);
  EXPECT_EQ(static_cast<std::uint16_t>(packet[9] | (packet[10] << 8)), 240);
  const auto encoded_ms = static_cast<std::uint32_t>(
    packet[11] | (packet[12] << 8) | (packet[13] << 16) | (packet[14] << 24));
  EXPECT_LE(
    static_cast<std::uint32_t>(encoded_ms - before_ms),
    static_cast<std::uint32_t>(after_ms - before_ms + 20));
  EXPECT_EQ(link_->stats().tx_packets, 1u);
}

TEST_F(UartLinkPtyTest, SendsCurrentPoseForNoTarget)
{
  AimPacketCommand command;
  command.has_target = false;
  command.fire = true;
  command.yaw_deg = 1.23;
  command.pitch_deg = -2.34;
  command.armor_x = 320;
  command.armor_y = 240;
  command.tx_timestamp_ms = 0xDEADBEEFu;

  link_->send(command);
  const auto packet = read_exact(master_fd_, 16);

  ASSERT_EQ(packet.size(), 16u);
  EXPECT_EQ(packet.front(), 0x43);
  EXPECT_EQ(packet[1], 0);
  EXPECT_EQ(packet[2], 0);
  EXPECT_EQ(static_cast<std::int16_t>(packet[3] | (packet[4] << 8)), 123);
  EXPECT_EQ(static_cast<std::int16_t>(packet[5] | (packet[6] << 8)), -234);
  EXPECT_EQ(static_cast<std::uint16_t>(packet[7] | (packet[8] << 8)), 320);
  EXPECT_EQ(static_cast<std::uint16_t>(packet[9] | (packet[10] << 8)), 240);
  EXPECT_EQ(packet.back(), 0xFF);
  EXPECT_EQ(link_->stats().tx_packets, 1u);
}

TEST_F(UartLinkPtyTest, ConcurrentSendCallsShareRateLimitState)
{
  constexpr std::size_t kThreadCount = 8;
  std::barrier start_line(static_cast<std::ptrdiff_t>(kThreadCount + 1));
  std::vector<std::thread> senders;
  senders.reserve(kThreadCount);
  for (std::size_t i = 0; i < kThreadCount; ++i) {
    senders.emplace_back([&] {
      AimPacketCommand command;
      command.has_target = true;
      start_line.arrive_and_wait();
      link_->send(command);
    });
  }
  start_line.arrive_and_wait();
  for (auto & sender : senders) {
    sender.join();
  }

  ASSERT_EQ(read_exact(master_fd_, 16).size(), 16u);
  EXPECT_EQ(link_->stats().tx_packets, 1u);
}

TEST_F(UartLinkPtyTest, ReassemblesFragmentedLegacyFeedback)
{
  const std::array<std::uint8_t, 8> packet{
    0xAA, 0x05, 0x00, 0x80, 0x00, 0x80, 0x01, 0xBB};
  write_all(master_fd_, std::span<const std::uint8_t>(packet.data(), 3));
  std::this_thread::sleep_for(5ms);
  write_all(master_fd_, std::span<const std::uint8_t>(packet.data() + 3, packet.size() - 3));

  ASSERT_TRUE(wait_until([&] { return link_->legacy_feedback_fresh(); }));
  EXPECT_TRUE(link_->feedback_fresh());
  const auto feedback = link_->latest_feedback();
  EXPECT_TRUE(feedback.valid);
  EXPECT_EQ(feedback.mode, 5);
  EXPECT_TRUE(feedback.shoot);
  EXPECT_NEAR(feedback.yaw_deg, 0.0, 0.01);
  EXPECT_NEAR(feedback.pitch_deg, 0.0, 0.01);
  const auto stats = link_->stats();
  EXPECT_GE(stats.rx_bytes, packet.size());
  EXPECT_EQ(stats.legacy_valid_frames, 1u);
}

TEST_F(UartLinkPtyTest, InvertsLegacyPitchForPoseWithoutChangingMechanicalFeedback)
{
  // 0x905A decodes to approximately +23 degrees in the EC legacy protocol.
  const std::array<std::uint8_t, 8> packet{
    0xAA, 0x05, 0x00, 0x80, 0x5A, 0x90, 0x00, 0xBB};
  write_all(master_fd_, packet);

  ASSERT_TRUE(wait_until([&] { return link_->legacy_feedback_fresh(); }));
  const auto feedback = link_->latest_feedback();
  EXPECT_NEAR(feedback.pitch_deg, 23.0, 0.01);

  std::optional<sf2::io::PoseLookup> pose;
  ASSERT_TRUE(wait_until([&] {
    pose = link_->pose_at(std::chrono::steady_clock::now());
    return pose.has_value();
  }));
  EXPECT_FALSE(pose->has_quaternion);
  EXPECT_NEAR(pose->pitch_deg, -23.0, 0.01);
}

TEST_F(UartLinkPtyTest, AcceptsZeroOptionalLatencyEchoWithoutUpdatingPose)
{
  const auto packet = latency_echo(wall_time_ms());
  write_all(master_fd_, std::span<const std::uint8_t>(packet.data(), 5));
  std::this_thread::sleep_for(5ms);
  write_all(master_fd_, std::span<const std::uint8_t>(packet.data() + 5, packet.size() - 5));

  ASSERT_TRUE(wait_until([&] { return link_->latency_echo_fresh(); }));
  EXPECT_GE(link_->latest_latency_ms(), 0.0);
  EXPECT_LT(link_->latest_latency_ms(), 1000.0);
  EXPECT_FALSE(link_->pose_at(std::chrono::steady_clock::now()).has_value());
  const auto stats = link_->stats();
  EXPECT_GE(stats.rx_bytes, packet.size());
  EXPECT_EQ(stats.latency_valid_frames, 1u);
}

TEST_F(UartLinkPtyTest, ZeroTimestampEchoRefreshesWithoutCreatingLatencySample)
{
  const auto packet = latency_echo(0u);
  write_all(master_fd_, packet);

  ASSERT_TRUE(wait_until([&] { return link_->latency_echo_fresh(); }));
  EXPECT_DOUBLE_EQ(link_->latest_latency_ms(), -1.0);
  const auto stats = link_->stats();
  EXPECT_EQ(stats.latency_valid_frames, 1u);
  EXPECT_EQ(stats.duplicate_latency_echoes, 0u);
  EXPECT_EQ(stats.out_of_window_latency_echoes, 0u);
}

TEST_F(UartLinkPtyTest, StoresNormalizedOptionalQuaternion)
{
  const auto packet = latency_echo(wall_time_ms(), 9500, 0x01);
  write_all(master_fd_, packet);

  std::optional<sf2::io::PoseLookup> pose;
  ASSERT_TRUE(wait_until([&] {
    pose = link_->pose_at(std::chrono::steady_clock::now());
    return pose.has_value();
  }));
  ASSERT_TRUE(pose->has_quaternion);
  EXPECT_NEAR(pose->quaternion.norm(), 1.0, 1e-9);
}

TEST_F(UartLinkPtyTest, AppliesConfiguredTransportDelayToPoseTimestamp)
{
  const auto packet = latency_echo(wall_time_ms(), 9500, 0x01);
  write_all(master_fd_, packet);

  std::optional<sf2::io::PoseLookup> pose;
  ASSERT_TRUE(wait_until([&] {
    pose = link_->pose_at(std::chrono::steady_clock::now());
    return pose.has_value();
  }));
  EXPECT_GE(pose->query_age_ms, 25.0);
  EXPECT_LE(pose->query_age_ms, 100.0);
}

TEST_F(UartLinkPtyTest, DisconnectClearsPartialFrameBeforeReconnect)
{
  const std::array<std::uint8_t, 8> legacy{
    0xAA, 0x09, 0x00, 0x80, 0x00, 0x80, 0x01, 0xBB};
  write_all(master_fd_, std::span<const std::uint8_t>(legacy.data(), 4));
  ASSERT_TRUE(wait_until([&] { return link_->stats().rx_bytes >= 4u; }));

  replace_pty();
  AimPacketCommand command;
  command.has_target = true;
  link_->send(command);
  ASSERT_TRUE(wait_until([&] {
    const auto stats = link_->stats();
    return stats.read_errors + stats.write_errors >= 1u;
  }));
  ASSERT_TRUE(wait_until([&] { return link_->is_open(); }, 2s));

  write_all(
    master_fd_, std::span<const std::uint8_t>(legacy.data() + 4, legacy.size() - 4));
  write_all(master_fd_, legacy);

  ASSERT_TRUE(wait_until([&] {
    return link_->stats().rx_bytes >= 16u && link_->legacy_feedback_fresh() &&
      link_->latest_feedback().mode == 9;
  }));
  EXPECT_EQ(link_->stats().legacy_valid_frames, 1u);
  EXPECT_EQ(link_->latest_feedback().mode, 9);
}

TEST_F(UartLinkPtyTest, ParsesLeadingNoiseAndStickyLegacyLatencyFrames)
{
  const std::array<std::uint8_t, 8> legacy{
    0xAA, 0x06, 0x00, 0x80, 0x00, 0x80, 0x01, 0xBB};
  const auto latency = latency_echo(wall_time_ms());
  std::vector<std::uint8_t> bytes{0x55, 0x99, 0x00};
  bytes.insert(bytes.end(), legacy.begin(), legacy.end());
  bytes.insert(bytes.end(), latency.begin(), latency.end());

  write_all(master_fd_, bytes);

  ASSERT_TRUE(wait_until([&] {
    const auto stats = link_->stats();
    return link_->legacy_feedback_fresh() && link_->latency_echo_fresh() &&
      stats.noise_bytes == 3u && stats.legacy_valid_frames == 1u &&
      stats.latency_valid_frames == 1u;
  }));
  const auto feedback = link_->latest_feedback();
  EXPECT_TRUE(feedback.valid);
  EXPECT_EQ(feedback.mode, 6);
  EXPECT_TRUE(feedback.shoot);
  const auto stats = link_->stats();
  EXPECT_EQ(stats.rx_bytes, bytes.size());
  EXPECT_EQ(stats.noise_bytes, 3u);
  EXPECT_EQ(stats.legacy_valid_frames, 1u);
  EXPECT_EQ(stats.latency_valid_frames, 1u);
}

TEST_F(UartLinkPtyTest, RejectsDuplicateAndOutOfWindowLatencySamples)
{
  const auto timestamp_ms = wall_time_ms() - 10u;
  const auto valid = latency_echo(timestamp_ms);
  write_all(master_fd_, valid);
  ASSERT_TRUE(wait_until([&] { return link_->latency_echo_fresh(); }));
  const auto first_latency_ms = link_->latest_latency_ms();

  write_all(master_fd_, valid);
  const auto stale = latency_echo(timestamp_ms - 2001u);
  write_all(master_fd_, stale);

  ASSERT_TRUE(wait_until([&] {
    const auto stats = link_->stats();
    return stats.latency_valid_frames == 3u && stats.duplicate_latency_echoes == 1u &&
      stats.out_of_window_latency_echoes == 1u;
  }));
  const auto stats = link_->stats();
  EXPECT_EQ(stats.duplicate_latency_echoes, 1u);
  EXPECT_EQ(stats.out_of_window_latency_echoes, 1u);
  EXPECT_DOUBLE_EQ(link_->latest_latency_ms(), first_latency_ms);
}

TEST_F(UartLinkPtyTest, DuplicateAndOutOfWindowEchoesStillRefreshFreshness)
{
  const auto timestamp_ms = wall_time_ms() - 10u;
  const auto valid = latency_echo(timestamp_ms);
  write_all(master_fd_, valid);
  ASSERT_TRUE(wait_until([&] { return link_->latency_echo_fresh(); }));
  const auto first_latency_ms = link_->latest_latency_ms();

  std::this_thread::sleep_for(220ms);
  ASSERT_FALSE(link_->latency_echo_fresh());
  write_all(master_fd_, valid);
  ASSERT_TRUE(wait_until([&] { return link_->latency_echo_fresh(); }));
  EXPECT_DOUBLE_EQ(link_->latest_latency_ms(), first_latency_ms);

  std::this_thread::sleep_for(220ms);
  ASSERT_FALSE(link_->latency_echo_fresh());
  const auto stale = latency_echo(timestamp_ms - 2001u);
  write_all(master_fd_, stale);
  ASSERT_TRUE(wait_until([&] { return link_->latency_echo_fresh(); }));
  EXPECT_DOUBLE_EQ(link_->latest_latency_ms(), first_latency_ms);
}

TEST_F(UartLinkPtyTest, LastErrorReflectsMostRecentFailureKind)
{
  AimPacketCommand command;
  command.has_target = true;
  link_->send(command);
  ASSERT_TRUE(wait_until([&] { return link_->is_open(); }));

  ::close(master_fd_);
  master_fd_ = -1;
  ASSERT_TRUE(wait_until([&] { return link_->stats().read_errors >= 1u; }, 2s));
  EXPECT_EQ(link_->stats().last_error_kind, "read");

  link_->send(command);
  ASSERT_TRUE(wait_until([&] { return link_->stats().open_errors >= 1u; }, 2s));
  EXPECT_EQ(link_->stats().last_error_kind, "open");
}

}  // namespace
