#include "UART_miniPC.h"
#include "V3GimbalOwnership.h"
#include "V3AimControl.h"
#include "V3EpochReset.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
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

struct IrqEntryTrace {
  std::uint32_t now_us;
  std::vector<char> events;
};

std::uint32_t capture_irq_time(void *context)
{
  auto *trace = static_cast<IrqEntryTrace *>(context);
  trace->events.push_back('T');
  return trace->now_us;
}

void run_generic_irq_handler(void *context)
{
  auto *trace = static_cast<IrqEntryTrace *>(context);
  trace->events.push_back('H');
  trace->now_us += 700u;
}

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

TEST(V3FirmwareScheduler, LocalResetRejectsOldCommandAndRecoversOnlyWithFreshEpoch)
{
  gimbal_v3_parser_t parser{};
  v3_command_mailbox_t box{};
  v3_aim_world_t world{};
  v3_aim_control_t controller{};
  v3_command_mailbox_init(&box, 1);
  gimbal_v3_parser_init(&parser);
  v3_aim_control_init(&controller);
  const v3_quaternion_t identity{1, 0, 0, 0};
  ASSERT_TRUE(v3_aim_world_init(&world, identity, identity, 1));
  ASSERT_TRUE(v3_aim_world_update(&world, identity, {0, 0, 0}, 1000));
  auto bytes = make_reference(7);
  ASSERT_EQ(v3_uart_feed_stream(&parser, &box, bytes.data(), bytes.size(),
    1000, true, nullptr, nullptr).references_published, 1u);
  v3_command_snapshot_t command{};
  ASSERT_TRUE(v3_command_mailbox_snapshot(&box, &command));
  const auto config = v3_aim_control_default_config();
  const v3_aim_control_limits_t limits{};
  auto attitude = v3_aim_world_snapshot(&world);
  auto reference = v3_reference_input_from_mailbox(&command, true);
  ASSERT_EQ(v3_aim_control_step(&controller, &reference, &attitude, &limits,
    1000, 0.002F, &config).mode, V3_CONTROL_AUTO_TRACK);
  const v3_sensor_snapshot_t sensor{identity, {0, 0, 0}, 2000};
  ASSERT_TRUE(v3_epoch_reset_apply(&world, &controller, &box, &sensor, &reference));
  attitude = v3_aim_world_snapshot(&world);
  EXPECT_EQ(attitude.pose_epoch, 2);
  const auto hold = v3_aim_control_step(&controller, &reference, &attitude,
    &limits, 2000, 0.002F, &config);
  EXPECT_EQ(hold.mode, V3_CONTROL_AUTO_HOLD);
  EXPECT_FALSE(hold.status_flags & (V3_STATUS_TARGET_ACTIVE | V3_STATUS_FIRE_OUTPUT));
  EXPECT_FLOAT_EQ(hold.yaw_rate_feedforward_rad_s, 0);
  EXPECT_FALSE(hold.fire_output);
  EXPECT_FALSE(v3_command_mailbox_snapshot(&box, &command));
  bytes = make_reference(8);
  EXPECT_EQ(v3_uart_feed_stream(&parser, &box, bytes.data(), bytes.size(),
    2100, true, nullptr, nullptr).references_published, 0u);
  EXPECT_TRUE(v3_command_mailbox_epoch_mismatch(&box));
  // A fresh new-epoch command must be accepted even after old-epoch rejection.
  gimbal_v3_reference_t fresh{};
  fresh.pose_epoch = 2;
  fresh.flags = V3_REFERENCE_CONTROL_ENABLE | V3_REFERENCE_TARGET_VALID;
  fresh.yaw_ref_urad = 200000;
  ASSERT_EQ(gimbal_v3_encode_reference(bytes.data(), bytes.size(), 9, 2200, &fresh), bytes.size());
  ASSERT_EQ(v3_uart_feed_stream(&parser, &box, bytes.data(), bytes.size(),
    2200, true, nullptr, nullptr).references_published, 1u);
  ASSERT_TRUE(v3_command_mailbox_snapshot(&box, &command));
  EXPECT_FALSE(v3_command_mailbox_epoch_mismatch(&box));
  reference = v3_reference_input_from_mailbox(&command, true);
  attitude = v3_aim_world_snapshot(&world);
  const auto output = v3_aim_control_step(&controller, &reference, &attitude,
    &limits, 2200, 0.002F, &config);
  EXPECT_EQ(output.mode, V3_CONTROL_AUTO_TRACK);
  EXPECT_NEAR(output.yaw_angle_set_rad, 0.2F, 1e-6F);
  EXPECT_FALSE(output.fire_output);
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

TEST(V3FirmwareScheduler, CarriesIdleReceiveTimestampIntoSyncQueue)
{
  const auto frame = make_sync_request(11u, 77u);
  gimbal_v3_parser_t parser{};
  v3_command_mailbox_t mailbox{};
  SyncQueue queue;
  gimbal_v3_parser_init(&parser);
  v3_command_mailbox_init(&mailbox, 1u);

  const auto result = v3_uart_feed_stream(
    &parser,
    &mailbox,
    frame.data(),
    frame.size(),
    7654321u,
    true,
    queue_sync,
    &queue);

  ASSERT_EQ(result.sync_requests_queued, 1u);
  ASSERT_EQ(queue.requests.size(), 1u);
  EXPECT_EQ(queue.requests.front().sync_id, 77u);
  EXPECT_EQ(queue.receive_times.front(), 7654321u);
}

TEST(V3FirmwareScheduler, CapturesPendingIdleBeforeGenericIrqSideEffects)
{
  IrqEntryTrace idle_trace{123456u, {}};
  const auto idle_entry = uart_miniPC_irq_enter(
    true, capture_irq_time, run_generic_irq_handler, &idle_trace);

  EXPECT_TRUE(idle_entry.idle_pending);
  EXPECT_EQ(idle_entry.received_at_us, 123456u);
  EXPECT_EQ(idle_trace.events, (std::vector<char>{'T', 'H'}));
  EXPECT_EQ(idle_trace.now_us, 124156u);

  IrqEntryTrace non_idle_trace{9000u, {}};
  const auto non_idle_entry = uart_miniPC_irq_enter(
    false, capture_irq_time, run_generic_irq_handler, &non_idle_trace);

  EXPECT_FALSE(non_idle_entry.idle_pending);
  EXPECT_EQ(non_idle_entry.received_at_us, 0u);
  EXPECT_EQ(non_idle_trace.events, (std::vector<char>{'H'}));
  EXPECT_EQ(non_idle_trace.now_us, 9700u);
}

namespace {

constexpr std::uint32_t wire_time_us(std::size_t bytes)
{
  return static_cast<std::uint32_t>(
    (bytes * 10u * 1000000u + 115200u - 1u) / 115200u);
}

}  // namespace

TEST(V3FirmwareScheduler, SustainsRatesUnderActual115200WireOccupancy)
{
  v3_uart_tx_dispatcher_t dispatcher{};
  v3_uart_tx_dispatcher_init(&dispatcher);
  std::deque<std::uint32_t> sync_arrivals;
  std::uint32_t state_count = 0u;
  std::uint32_t telemetry_count = 0u;
  std::uint32_t sync_response_count = 0u;
  std::uint32_t maximum_sync_depth = 0u;
  std::uint32_t maximum_sync_latency_us = 0u;
  std::uint32_t busy_until_us = 0u;

  for (std::uint32_t now_us = 0u; now_us < 1100000u; ++now_us) {
    if (now_us < 1000000u && (now_us % 5000u) == 0u) {
      v3_uart_tx_dispatcher_note_tick(&dispatcher, now_us / 5000u);
    }
    if (now_us < 1000000u && (now_us % 20000u) == 15000u) {
      sync_arrivals.push_back(now_us);
      maximum_sync_depth = std::max(
        maximum_sync_depth,
        static_cast<std::uint32_t>(sync_arrivals.size()));
    }

    if (now_us < busy_until_us) {
      continue;
    }
    const auto selected = v3_uart_tx_dispatcher_peek(
      &dispatcher, !sync_arrivals.empty());
    if (selected == V3_UART_TX_STATE) {
      v3_uart_tx_dispatcher_accept(&dispatcher, selected);
      ++state_count;
      busy_until_us = now_us + wire_time_us(GIMBAL_V3_STATE_FRAME_SIZE);
    } else if (selected == V3_UART_TX_SYNC_RESPONSE) {
      v3_uart_tx_dispatcher_accept(&dispatcher, selected);
      ASSERT_FALSE(sync_arrivals.empty());
      maximum_sync_latency_us = std::max(
        maximum_sync_latency_us, now_us - sync_arrivals.front());
      sync_arrivals.pop_front();
      ++sync_response_count;
      busy_until_us =
        now_us + wire_time_us(GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE);
    } else if (selected == V3_UART_TX_TELEMETRY) {
      v3_uart_tx_dispatcher_accept(&dispatcher, selected);
      ++telemetry_count;
      busy_until_us =
        now_us + wire_time_us(GIMBAL_V3_TELEMETRY_FRAME_SIZE);
    }
  }

  EXPECT_EQ(state_count, 100u);
  EXPECT_EQ(telemetry_count, 20u);
  EXPECT_EQ(sync_response_count, 50u);
  EXPECT_TRUE(sync_arrivals.empty());
  EXPECT_LE(maximum_sync_depth, 2u);
  EXPECT_LE(maximum_sync_latency_us, 20000u);
  EXPECT_EQ(dispatcher.state_coalesced_count, 0u);
  EXPECT_EQ(dispatcher.telemetry_coalesced_count, 0u);
}

TEST(V3FirmwareScheduler, KeepsPendingWorkUntilDmaAcceptsIt)
{
  v3_uart_tx_dispatcher_t dispatcher{};
  v3_uart_tx_dispatcher_init(&dispatcher);
  v3_uart_tx_dispatcher_note_tick(&dispatcher, 0u);

  EXPECT_EQ(
    v3_uart_tx_dispatcher_peek(&dispatcher, false),
    V3_UART_TX_STATE);
  EXPECT_EQ(
    v3_uart_tx_dispatcher_peek(&dispatcher, false),
    V3_UART_TX_STATE);
  v3_uart_tx_dispatcher_accept(&dispatcher, V3_UART_TX_STATE);
  EXPECT_EQ(
    v3_uart_tx_dispatcher_peek(&dispatcher, false),
    V3_UART_TX_NONE);
}

TEST(V3FirmwareScheduler, CoalescesAndCountsMissedTelemetry)
{
  v3_uart_tx_dispatcher_t dispatcher{};
  v3_uart_tx_dispatcher_init(&dispatcher);

  v3_uart_tx_dispatcher_note_tick(&dispatcher, 5u);
  v3_uart_tx_dispatcher_note_tick(&dispatcher, 15u);

  EXPECT_EQ(dispatcher.telemetry_coalesced_count, 1u);
  EXPECT_EQ(
    v3_uart_tx_dispatcher_peek(&dispatcher, false),
    V3_UART_TX_TELEMETRY);
}

TEST(V3FirmwareScheduler, LegacyParserIgnoresValidFrameInStaleTail)
{
  std::array<std::uint8_t, 128> dma_buffer{};
  dma_buffer[32] = AIM_HEADER_SOF;
  dma_buffer[32 + UART_MINI_PC_INFO_AIM_LEN - 1u] = AIM_HEADER_EOF;
  std::size_t offset = 0u;

  EXPECT_FALSE(uart_miniPC_legacy_find_aim_frame(
    dma_buffer.data(), 7u, 0u, &offset));
  EXPECT_TRUE(uart_miniPC_legacy_find_aim_frame(
    dma_buffer.data(),
    32u + UART_MINI_PC_INFO_AIM_LEN,
    0u,
    &offset));
  EXPECT_EQ(offset, 32u);
}

TEST(V3GimbalOwnership, EnforcesEveryVehicleOwnershipGate)
{
  EXPECT_EQ(
    v3_gimbal_select_owner(false, 2u, true),
    V3_GIMBAL_OWNER_STOP);
  EXPECT_EQ(
    v3_gimbal_select_owner(true, 0u, true),
    V3_GIMBAL_OWNER_STOP);
  EXPECT_EQ(
    v3_gimbal_select_owner(true, 1u, true),
    V3_GIMBAL_OWNER_MANUAL);
  EXPECT_EQ(
    v3_gimbal_select_owner(true, 2u, false),
    V3_GIMBAL_OWNER_STOP);
  EXPECT_EQ(
    v3_gimbal_select_owner(true, 2u, true),
    V3_GIMBAL_OWNER_V3_AUTO);
  EXPECT_EQ(
    v3_gimbal_select_owner(true, 99u, true),
    V3_GIMBAL_OWNER_STOP);
}
