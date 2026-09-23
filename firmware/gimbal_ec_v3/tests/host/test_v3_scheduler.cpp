#include "UART_miniPC.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

namespace {

std::array<std::uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE>
make_reference(std::uint16_t sequence)
{
  gimbal_v3_reference_t reference{};
  reference.pose_epoch = 1u;
  reference.flags = 0x0003u;
  reference.yaw_ref_urad = 100000;
  std::array<std::uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> frame{};
  EXPECT_EQ(gimbal_v3_encode_reference(
              frame.data(), frame.size(), sequence, 1000u, &reference),
            frame.size());
  return frame;
}

std::array<std::uint8_t, GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE>
make_sync_request(std::uint16_t sequence, std::uint16_t sync_id)
{
  const gimbal_v3_sync_request_t request{sync_id, 123456u + sync_id};
  std::array<std::uint8_t, GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE> frame{};
  EXPECT_EQ(gimbal_v3_encode_sync_request(
              frame.data(), frame.size(), sequence, 2000u, &request),
            frame.size());
  return frame;
}

struct SyncQueue {
  std::vector<gimbal_v3_sync_request_t> requests;
  std::vector<std::uint32_t> receive_times;
};

void queue_sync(
  const gimbal_v3_sync_request_t *request,
  std::uint32_t received_at_us,
  void *context)
{
  auto *queue = static_cast<SyncQueue *>(context);
  queue->requests.push_back(*request);
  queue->receive_times.push_back(received_at_us);
}

}  // namespace

TEST(V3FirmwareScheduler, FeedsOneReferenceAcrossDmaChunks)
{
  const auto frame = make_reference(7u);
  gimbal_v3_parser_t parser{};
  v3_command_mailbox_t mailbox{};
  gimbal_v3_parser_init(&parser);
  v3_command_mailbox_init(&mailbox, 1u);

  const auto first = v3_uart_feed_stream(
    &parser, &mailbox, frame.data(), 7u, 100u, true, nullptr, nullptr);
  const auto second = v3_uart_feed_stream(
    &parser, &mailbox, frame.data() + 7u, 19u, 200u, true, nullptr, nullptr);
  const auto third = v3_uart_feed_stream(
    &parser, &mailbox, frame.data() + 26u, 22u, 300u, true, nullptr, nullptr);

  EXPECT_EQ(first.references_published, 0u);
  EXPECT_EQ(second.references_published, 0u);
  EXPECT_EQ(third.references_published, 1u);
  v3_command_snapshot_t snapshot{};
  ASSERT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
  EXPECT_EQ(snapshot.sequence, 7u);
  EXPECT_EQ(snapshot.received_at_us, 300u);
}

TEST(V3FirmwareScheduler, RecoversFromNoiseAndPublishesTwoFramesInOneChunk)
{
  const auto first_frame = make_reference(8u);
  const auto second_frame = make_reference(9u);
  std::vector<std::uint8_t> bytes{0x00u, 0xA5u, 0x01u, 0x5Au};
  bytes.insert(bytes.end(), first_frame.begin(), first_frame.end());
  bytes.insert(bytes.end(), second_frame.begin(), second_frame.end());
  gimbal_v3_parser_t parser{};
  v3_command_mailbox_t mailbox{};
  gimbal_v3_parser_init(&parser);
  v3_command_mailbox_init(&mailbox, 1u);

  const auto result = v3_uart_feed_stream(
    &parser, &mailbox, bytes.data(), bytes.size(), 400u, true, nullptr, nullptr);

  EXPECT_EQ(result.frames_decoded, 2u);
  EXPECT_EQ(result.references_published, 2u);
  v3_command_snapshot_t snapshot{};
  ASSERT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
  EXPECT_EQ(snapshot.sequence, 9u);
}

TEST(V3FirmwareScheduler, InactiveProtocolCannotPublishControlReference)
{
  const auto frame = make_reference(10u);
  gimbal_v3_parser_t parser{};
  v3_command_mailbox_t mailbox{};
  gimbal_v3_parser_init(&parser);
  v3_command_mailbox_init(&mailbox, 1u);

  const auto result = v3_uart_feed_stream(
    &parser,
    &mailbox,
    frame.data(),
    frame.size(),
    500u,
    false,
    nullptr,
    nullptr);

  EXPECT_EQ(result.reference_frames, 1u);
  EXPECT_EQ(result.references_published, 0u);
  v3_command_snapshot_t snapshot{};
  EXPECT_FALSE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
}

TEST(V3FirmwareScheduler, SchedulesExactRatesAndRepliesToEverySyncRequest)
{
  gimbal_v3_parser_t parser{};
  v3_command_mailbox_t mailbox{};
  SyncQueue sync_queue;
  gimbal_v3_parser_init(&parser);
  v3_command_mailbox_init(&mailbox, 1u);
  const std::array<std::uint32_t, 4> request_ticks{11u, 71u, 131u, 191u};
  std::size_t request_index = 0u;
  std::uint32_t state_count = 0u;
  std::uint32_t telemetry_count = 0u;
  std::uint32_t sync_response_count = 0u;
  std::uint32_t telemetry_skipped = 0u;

  for (std::uint32_t tick = 0u; tick < 200u; ++tick) {
    if (request_index < request_ticks.size() &&
        tick == request_ticks[request_index]) {
      const auto frame = make_sync_request(
        static_cast<std::uint16_t>(request_index + 1u),
        static_cast<std::uint16_t>(100u + request_index));
      const auto result = v3_uart_feed_stream(
        &parser,
        &mailbox,
        frame.data(),
        frame.size(),
        tick * 5000u,
        true,
        queue_sync,
        &sync_queue);
      ASSERT_EQ(result.sync_requests_queued, 1u);
      ++request_index;
    }

    const auto selected = v3_uart_select_tx(
      tick, true, sync_response_count < sync_queue.requests.size(),
      &telemetry_skipped);
    if (selected == V3_UART_TX_STATE) {
      ++state_count;
    } else if (selected == V3_UART_TX_SYNC_RESPONSE) {
      ++sync_response_count;
    } else if (selected == V3_UART_TX_TELEMETRY) {
      ++telemetry_count;
    }
  }

  EXPECT_EQ(state_count, 100u);
  EXPECT_EQ(telemetry_count, 20u);
  EXPECT_EQ(sync_response_count, sync_queue.requests.size());
  EXPECT_EQ(sync_response_count, request_ticks.size());
  EXPECT_EQ(telemetry_skipped, 0u);
  ASSERT_EQ(sync_queue.receive_times.size(), request_ticks.size());
  EXPECT_EQ(sync_queue.receive_times.front(), request_ticks.front() * 5000u);
}

TEST(V3FirmwareScheduler, CountsTelemetrySkippedByBusyDmaOrSyncPriority)
{
  std::uint32_t skipped = 0u;
  EXPECT_EQ(v3_uart_select_tx(5u, false, false, &skipped), V3_UART_TX_NONE);
  EXPECT_EQ(skipped, 1u);
  EXPECT_EQ(
    v3_uart_select_tx(15u, true, true, &skipped),
    V3_UART_TX_SYNC_RESPONSE);
  EXPECT_EQ(skipped, 2u);
}
