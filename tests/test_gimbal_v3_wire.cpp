#include "gimbal_v3_wire.h"

#include <array>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

namespace {

uint16_t independent_crc16_ccitt_false(const uint8_t* bytes, size_t size)
{
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(bytes[i]) << 8;
    for (unsigned bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) != 0u ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

template <size_t N>
void update_crc(std::array<uint8_t, N>* frame)
{
  const uint16_t crc = independent_crc16_ccitt_false(frame->data() + 2, N - 6);
  (*frame)[N - 4] = static_cast<uint8_t>(crc);
  (*frame)[N - 3] = static_cast<uint8_t>(crc >> 8);
}

const std::array<uint8_t, GIMBAL_V3_STATE_FRAME_SIZE>& state_golden_vector()
{
  static const std::array<uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> vector{
    0xA5,0x5A,0x03,0x81,0x2C,0x00,0x57,0x13,0x88,0x77,0x66,0x55,
    0x34,0x12,0x02,0x00,0x55,0x0A,0x89,0x67,0xDE,0xBC,0x00,0x00,
    0x40,0x30,0x20,0x10,0x00,0xC0,0x00,0x40,0xFF,0xFF,0x01,0x00,
    0x04,0x03,0x02,0x01,0xB0,0x3C,0xFF,0xFF,0xA0,0x86,0x01,0x00,
    0x60,0x79,0xFE,0xFF,0x22,0x11,0x44,0x33,0x11,0xA8,0x0D,0x0A};
  return vector;
}

const std::array<uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE>& telemetry_golden_vector()
{
  static const std::array<uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE> vector{
    0xA5,0x5A,0x03,0x82,0x2C,0x00,0x68,0x24,0x0D,0x0C,0x0B,0x0A,
    0x04,0x03,0x02,0x01,0xFE,0xFF,0xFF,0xFF,0xA0,0x86,0x01,0x00,
    0x60,0x79,0xFE,0xFF,0x00,0x00,0x00,0x80,0xFF,0xFF,0xFF,0x7F,
    0x18,0xFC,0xE8,0x03,0x55,0xAA,0x2E,0xFB,0x22,0x11,0x44,0x33,
    0x66,0x55,0x88,0x77,0xAA,0x99,0xCC,0xBB,0x09,0x19,0x0D,0x0A};
  return vector;
}

const std::array<uint8_t, GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE>& sync_request_golden_vector()
{
  static const std::array<uint8_t, GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE> vector{
    0xA5,0x5A,0x03,0x02,0x08,0x00,0xFF,0xFF,0x44,0x33,0x22,0x11,
    0xEF,0xBE,0x00,0x00,0x04,0x03,0x02,0x01,0x64,0x58,0x0D,0x0A};
  return vector;
}

const std::array<uint8_t, GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE>& sync_response_golden_vector()
{
  static const std::array<uint8_t, GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE> vector{
    0xA5,0x5A,0x03,0x83,0x10,0x00,0xEF,0xCD,0x04,0x03,0x02,0x01,
    0x0B,0x0A,0x00,0x00,0x44,0x33,0x22,0x11,0x88,0x77,0x66,0x55,
    0xCC,0xBB,0xAA,0x99,0x3F,0xC9,0x0D,0x0A};
  return vector;
}

}  // namespace

TEST(GimbalV3Wire, HasApprovedFixedFrameSizesAndCrcCoverage)
{
  EXPECT_EQ(GIMBAL_V3_REFERENCE_FRAME_SIZE, 48u);
  EXPECT_EQ(GIMBAL_V3_STATE_FRAME_SIZE, 60u);
  EXPECT_EQ(GIMBAL_V3_TELEMETRY_FRAME_SIZE, 60u);
  EXPECT_EQ(GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE, 24u);
  EXPECT_EQ(GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE, 32u);

  const std::array<uint8_t, 42> crc_coverage{
    0x03,0x01,0x20,0x00,0x34,0x12,0x00,0x00,0x00,0x01,
    0x01,0x00,0x3B,0x00,0x00,0x00,0x02,0x01,0xA0,0x86,
    0x01,0x00,0xB0,0x3C,0xFF,0xFF,0x40,0x0D,0x03,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00};
  EXPECT_EQ(independent_crc16_ccitt_false(crc_coverage.data(), crc_coverage.size()), 0x7E3Du);
  EXPECT_EQ(gimbal_v3_crc16_ccitt_false(crc_coverage.data(), crc_coverage.size()), 0x7E3Du);
}

TEST(GimbalV3Wire, EncodesApprovedReferenceGoldenVector)
{
  gimbal_v3_reference_t ref{};
  ref.pose_epoch = 1;
  ref.flags = 0x003B;
  ref.reference_time_ec_us = 0x01020000;
  ref.yaw_ref_urad = 100000;
  ref.pitch_ref_urad = -50000;
  ref.yaw_vel_ref_urad_s = 200000;

  std::array<uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> out{};
  const auto size = gimbal_v3_encode_reference(
    out.data(), out.size(), 0x1234, 0x01000000, &ref);
  const std::array<uint8_t, 48> expected{
    0xA5,0x5A,0x03,0x01,0x20,0x00,0x34,0x12,0x00,0x00,0x00,0x01,
    0x01,0x00,0x3B,0x00,0x00,0x00,0x02,0x01,0xA0,0x86,0x01,0x00,
    0xB0,0x3C,0xFF,0xFF,0x40,0x0D,0x03,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3D,0x7E,0x0D,0x0A};
  EXPECT_EQ(size, expected.size());
  EXPECT_EQ(out, expected);
}

TEST(GimbalV3Wire, ReferenceRoundTripsSignedExtremesAndHeaderWrap)
{
  const gimbal_v3_reference_t expected{
    0xFFFFu, 0x003Fu, 0xFFFFFFFFu,
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()};
  std::array<uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> frame{};
  ASSERT_EQ(gimbal_v3_encode_reference(frame.data(), frame.size(), 0xFFFFu, 0xFFFFFFFFu, &expected), frame.size());
  EXPECT_EQ(frame[6], 0xFFu);
  EXPECT_EQ(frame[7], 0xFFu);
  EXPECT_EQ(frame[8], 0xFFu);
  EXPECT_EQ(frame[11], 0xFFu);
  gimbal_v3_reference_t actual{};
  ASSERT_TRUE(gimbal_v3_decode_reference(frame.data(), frame.size(), &actual));
  EXPECT_EQ(actual.pose_epoch, expected.pose_epoch);
  EXPECT_EQ(actual.flags, expected.flags);
  EXPECT_EQ(actual.reference_time_ec_us, expected.reference_time_ec_us);
  EXPECT_EQ(actual.yaw_ref_urad, expected.yaw_ref_urad);
  EXPECT_EQ(actual.pitch_ref_urad, expected.pitch_ref_urad);
  EXPECT_EQ(actual.yaw_vel_ref_urad_s, expected.yaw_vel_ref_urad_s);
  EXPECT_EQ(actual.pitch_vel_ref_urad_s, expected.pitch_vel_ref_urad_s);
  EXPECT_EQ(actual.yaw_acc_ref_urad_s2, expected.yaw_acc_ref_urad_s2);
  EXPECT_EQ(actual.pitch_acc_ref_urad_s2, expected.pitch_acc_ref_urad_s2);
}

TEST(GimbalV3Wire, RejectsReferenceCorruptionReservedFlagsAndInsufficientCapacity)
{
  std::array<uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> frame{
    0xA5,0x5A,0x03,0x01,0x20,0x00,0x34,0x12,0x00,0x00,0x00,0x01,
    0x01,0x00,0x3B,0x00,0x00,0x00,0x02,0x01,0xA0,0x86,0x01,0x00,
    0xB0,0x3C,0xFF,0xFF,0x40,0x0D,0x03,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3D,0x7E,0x0D,0x0A};
  gimbal_v3_reference_t decoded{};
  auto corrupted = frame;
  corrupted[20] ^= 0x01u;
  EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
  corrupted = frame;
  corrupted[0] = 0u;
  EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
  corrupted = frame;
  corrupted[2] = 0x04u;
  update_crc(&corrupted);
  EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
  corrupted = frame;
  corrupted[3] = GIMBAL_V3_MSG_STATE;
  update_crc(&corrupted);
  EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
  corrupted = frame;
  corrupted[4] = 0x1Fu;
  update_crc(&corrupted);
  EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
  corrupted = frame;
  corrupted[14] |= 0x40u;
  update_crc(&corrupted);
  EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
  gimbal_v3_reference_t valid{};
  valid.flags = 0x0040u;
  EXPECT_EQ(gimbal_v3_encode_reference(frame.data(), frame.size(), 0u, 0u, &valid), 0u);
  valid.flags = 0u;
  EXPECT_EQ(gimbal_v3_encode_reference(frame.data(), frame.size() - 1u, 0u, 0u, &valid), 0u);
}

TEST(GimbalV3Wire, StateRoundTripsWireLimitsAndRejectsInvalidEnumsReservedBits)
{
  const gimbal_v3_state_t expected{
    0xFFFFu, GIMBAL_V3_CONTROL_MODE_FAULT, 0x1FFFu, 0xFFFFu, 0xFFFFu, 0xFFFFFFFFu,
    std::numeric_limits<int16_t>::min(), std::numeric_limits<int16_t>::max(),
    std::numeric_limits<int16_t>::min(), std::numeric_limits<int16_t>::max(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(), 0xFFFFu, 0xFFFFu};
  std::array<uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> frame{};
  ASSERT_EQ(gimbal_v3_encode_state(frame.data(), frame.size(), 0u, 1u, &expected), frame.size());
  gimbal_v3_state_t actual{};
  ASSERT_TRUE(gimbal_v3_decode_state(frame.data(), frame.size(), &actual));
  EXPECT_EQ(actual.pose_epoch, expected.pose_epoch);
  EXPECT_EQ(actual.control_mode, expected.control_mode);
  EXPECT_EQ(actual.status_flags, expected.status_flags);
  EXPECT_EQ(actual.last_command_sequence, expected.last_command_sequence);
  EXPECT_EQ(actual.command_age_ms, expected.command_age_ms);
  EXPECT_EQ(actual.echo_reference_time_ec_us, expected.echo_reference_time_ec_us);
  EXPECT_EQ(actual.qw_q14, expected.qw_q14);
  EXPECT_EQ(actual.qx_q14, expected.qx_q14);
  EXPECT_EQ(actual.qy_q14, expected.qy_q14);
  EXPECT_EQ(actual.qz_q14, expected.qz_q14);
  EXPECT_EQ(actual.yaw_actual_urad, expected.yaw_actual_urad);
  EXPECT_EQ(actual.pitch_actual_urad, expected.pitch_actual_urad);
  EXPECT_EQ(actual.yaw_rate_actual_urad_s, expected.yaw_rate_actual_urad_s);
  EXPECT_EQ(actual.pitch_rate_actual_urad_s, expected.pitch_rate_actual_urad_s);
  EXPECT_EQ(actual.bullet_speed_mm_s, expected.bullet_speed_mm_s);
  EXPECT_EQ(actual.bullet_count, expected.bullet_count);

  auto invalid = expected;
  invalid.control_mode = 4u;
  EXPECT_EQ(gimbal_v3_encode_state(frame.data(), frame.size(), 0u, 1u, &invalid), 0u);
  invalid = expected;
  invalid.status_flags = 0x2000u;
  EXPECT_EQ(gimbal_v3_encode_state(frame.data(), frame.size(), 0u, 1u, &invalid), 0u);
}

TEST(GimbalV3Wire, StateEncodesAndDecodesIndependentGoldenVector)
{
  const gimbal_v3_state_t value{
    0x1234u, GIMBAL_V3_CONTROL_MODE_AUTO_TRACK, 0x0A55u, 0x6789u, 0xBCDEu, 0x10203040u,
    -16384, 16384, -1, 1, 0x01020304, -50000, 100000, -100000, 0x1122u, 0x3344u};
  std::array<uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> encoded{};
  EXPECT_EQ(gimbal_v3_encode_state(encoded.data(), encoded.size(), 0x1357u, 0x55667788u, &value), encoded.size());
  EXPECT_EQ(encoded, state_golden_vector());

  gimbal_v3_state_t decoded{};
  ASSERT_TRUE(gimbal_v3_decode_state(state_golden_vector().data(), state_golden_vector().size(), &decoded));
  EXPECT_EQ(decoded.pose_epoch, value.pose_epoch);
  EXPECT_EQ(decoded.control_mode, value.control_mode);
  EXPECT_EQ(decoded.status_flags, value.status_flags);
  EXPECT_EQ(decoded.last_command_sequence, value.last_command_sequence);
  EXPECT_EQ(decoded.command_age_ms, value.command_age_ms);
  EXPECT_EQ(decoded.echo_reference_time_ec_us, value.echo_reference_time_ec_us);
  EXPECT_EQ(decoded.qw_q14, value.qw_q14);
  EXPECT_EQ(decoded.qx_q14, value.qx_q14);
  EXPECT_EQ(decoded.qy_q14, value.qy_q14);
  EXPECT_EQ(decoded.qz_q14, value.qz_q14);
  EXPECT_EQ(decoded.yaw_actual_urad, value.yaw_actual_urad);
  EXPECT_EQ(decoded.pitch_actual_urad, value.pitch_actual_urad);
  EXPECT_EQ(decoded.yaw_rate_actual_urad_s, value.yaw_rate_actual_urad_s);
  EXPECT_EQ(decoded.pitch_rate_actual_urad_s, value.pitch_rate_actual_urad_s);
  EXPECT_EQ(decoded.bullet_speed_mm_s, value.bullet_speed_mm_s);
  EXPECT_EQ(decoded.bullet_count, value.bullet_count);
}

TEST(GimbalV3Wire, TelemetryRoundTripsRangeBoundariesAndRejectsOutOfRangeOutput)
{
  const gimbal_v3_telemetry_t expected{
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
    std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
    -1000, 1000, 0xFFFFu, std::numeric_limits<int16_t>::min(), 0xFFFFu, 0xFFFFu,
    0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};
  std::array<uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE> frame{};
  ASSERT_EQ(gimbal_v3_encode_telemetry(frame.data(), frame.size(), 1u, 2u, &expected), frame.size());
  gimbal_v3_telemetry_t actual{};
  ASSERT_TRUE(gimbal_v3_decode_telemetry(frame.data(), frame.size(), &actual));
  EXPECT_EQ(actual.yaw_position_error_urad, expected.yaw_position_error_urad);
  EXPECT_EQ(actual.pitch_position_error_urad, expected.pitch_position_error_urad);
  EXPECT_EQ(actual.yaw_rate_reference_urad_s, expected.yaw_rate_reference_urad_s);
  EXPECT_EQ(actual.pitch_rate_reference_urad_s, expected.pitch_rate_reference_urad_s);
  EXPECT_EQ(actual.yaw_rate_error_urad_s, expected.yaw_rate_error_urad_s);
  EXPECT_EQ(actual.pitch_rate_error_urad_s, expected.pitch_rate_error_urad_s);
  EXPECT_EQ(actual.yaw_output_permille, expected.yaw_output_permille);
  EXPECT_EQ(actual.pitch_output_permille, expected.pitch_output_permille);
  EXPECT_EQ(actual.yaw_encoder, expected.yaw_encoder);
  EXPECT_EQ(actual.pitch_motor_mdeg, expected.pitch_motor_mdeg);
  EXPECT_EQ(actual.control_loop_dt_us, expected.control_loop_dt_us);
  EXPECT_EQ(actual.control_loop_dt_max_us, expected.control_loop_dt_max_us);
  EXPECT_EQ(actual.rx_crc_error_count, expected.rx_crc_error_count);
  EXPECT_EQ(actual.rx_drop_count, expected.rx_drop_count);
  EXPECT_EQ(actual.yaw_saturation_count, expected.yaw_saturation_count);
  EXPECT_EQ(actual.pitch_saturation_count, expected.pitch_saturation_count);

  auto invalid = expected;
  invalid.yaw_output_permille = -1001;
  EXPECT_EQ(gimbal_v3_encode_telemetry(frame.data(), frame.size(), 1u, 2u, &invalid), 0u);
  invalid = expected;
  invalid.pitch_output_permille = 1001;
  EXPECT_EQ(gimbal_v3_encode_telemetry(frame.data(), frame.size(), 1u, 2u, &invalid), 0u);
}

TEST(GimbalV3Wire, TelemetryEncodesAndDecodesIndependentGoldenVector)
{
  const gimbal_v3_telemetry_t value{
    0x01020304, -2, 100000, -100000, std::numeric_limits<int32_t>::min(),
    std::numeric_limits<int32_t>::max(), -1000, 1000, 0xAA55u, -1234, 0x1122u,
    0x3344u, 0x5566u, 0x7788u, 0x99AAu, 0xBBCCu};
  std::array<uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE> encoded{};
  EXPECT_EQ(gimbal_v3_encode_telemetry(encoded.data(), encoded.size(), 0x2468u, 0x0A0B0C0Du, &value), encoded.size());
  EXPECT_EQ(encoded, telemetry_golden_vector());

  gimbal_v3_telemetry_t decoded{};
  ASSERT_TRUE(gimbal_v3_decode_telemetry(telemetry_golden_vector().data(), telemetry_golden_vector().size(), &decoded));
  EXPECT_EQ(decoded.yaw_position_error_urad, value.yaw_position_error_urad);
  EXPECT_EQ(decoded.pitch_position_error_urad, value.pitch_position_error_urad);
  EXPECT_EQ(decoded.yaw_rate_reference_urad_s, value.yaw_rate_reference_urad_s);
  EXPECT_EQ(decoded.pitch_rate_reference_urad_s, value.pitch_rate_reference_urad_s);
  EXPECT_EQ(decoded.yaw_rate_error_urad_s, value.yaw_rate_error_urad_s);
  EXPECT_EQ(decoded.pitch_rate_error_urad_s, value.pitch_rate_error_urad_s);
  EXPECT_EQ(decoded.yaw_output_permille, value.yaw_output_permille);
  EXPECT_EQ(decoded.pitch_output_permille, value.pitch_output_permille);
  EXPECT_EQ(decoded.yaw_encoder, value.yaw_encoder);
  EXPECT_EQ(decoded.pitch_motor_mdeg, value.pitch_motor_mdeg);
  EXPECT_EQ(decoded.control_loop_dt_us, value.control_loop_dt_us);
  EXPECT_EQ(decoded.control_loop_dt_max_us, value.control_loop_dt_max_us);
  EXPECT_EQ(decoded.rx_crc_error_count, value.rx_crc_error_count);
  EXPECT_EQ(decoded.rx_drop_count, value.rx_drop_count);
  EXPECT_EQ(decoded.yaw_saturation_count, value.yaw_saturation_count);
  EXPECT_EQ(decoded.pitch_saturation_count, value.pitch_saturation_count);
}

TEST(GimbalV3Wire, SyncMessagesRoundTripAndRejectReservedFields)
{
  const gimbal_v3_sync_request_t request{0xFFFFu, 0xFFFFFFFFu};
  std::array<uint8_t, GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE> request_frame{};
  ASSERT_EQ(gimbal_v3_encode_sync_request(request_frame.data(), request_frame.size(), 0xFFFFu, 0u, &request), request_frame.size());
  gimbal_v3_sync_request_t decoded_request{};
  ASSERT_TRUE(gimbal_v3_decode_sync_request(request_frame.data(), request_frame.size(), &decoded_request));
  EXPECT_EQ(decoded_request.sync_id, request.sync_id);
  EXPECT_EQ(decoded_request.t1_vision_us, request.t1_vision_us);

  const gimbal_v3_sync_response_t response{0u, 0xFFFFFFFFu, 0u, 0xFFFFFFFFu};
  std::array<uint8_t, GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE> response_frame{};
  ASSERT_EQ(gimbal_v3_encode_sync_response(response_frame.data(), response_frame.size(), 0u, 0xFFFFFFFFu, &response), response_frame.size());
  gimbal_v3_sync_response_t decoded_response{};
  ASSERT_TRUE(gimbal_v3_decode_sync_response(response_frame.data(), response_frame.size(), &decoded_response));
  EXPECT_EQ(decoded_response.sync_id, response.sync_id);
  EXPECT_EQ(decoded_response.t1_vision_us, response.t1_vision_us);
  EXPECT_EQ(decoded_response.t2_ec_receive_us, response.t2_ec_receive_us);
  EXPECT_EQ(decoded_response.t3_ec_send_us, response.t3_ec_send_us);

  request_frame[14] = 1u;
  update_crc(&request_frame);
  EXPECT_FALSE(gimbal_v3_decode_sync_request(request_frame.data(), request_frame.size(), &decoded_request));
}

TEST(GimbalV3Wire, SyncMessagesEncodeAndDecodeIndependentGoldenVectors)
{
  const gimbal_v3_sync_request_t request{0xBEEFu, 0x01020304u};
  std::array<uint8_t, GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE> encoded_request{};
  EXPECT_EQ(gimbal_v3_encode_sync_request(encoded_request.data(), encoded_request.size(), 0xFFFFu, 0x11223344u, &request), encoded_request.size());
  EXPECT_EQ(encoded_request, sync_request_golden_vector());
  gimbal_v3_sync_request_t decoded_request{};
  ASSERT_TRUE(gimbal_v3_decode_sync_request(sync_request_golden_vector().data(), sync_request_golden_vector().size(), &decoded_request));
  EXPECT_EQ(decoded_request.sync_id, request.sync_id);
  EXPECT_EQ(decoded_request.t1_vision_us, request.t1_vision_us);

  const gimbal_v3_sync_response_t response{0x0A0Bu, 0x11223344u, 0x55667788u, 0x99AABBCCu};
  std::array<uint8_t, GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE> encoded_response{};
  EXPECT_EQ(gimbal_v3_encode_sync_response(encoded_response.data(), encoded_response.size(), 0xCDEFu, 0x01020304u, &response), encoded_response.size());
  EXPECT_EQ(encoded_response, sync_response_golden_vector());
  gimbal_v3_sync_response_t decoded_response{};
  ASSERT_TRUE(gimbal_v3_decode_sync_response(sync_response_golden_vector().data(), sync_response_golden_vector().size(), &decoded_response));
  EXPECT_EQ(decoded_response.sync_id, response.sync_id);
  EXPECT_EQ(decoded_response.t1_vision_us, response.t1_vision_us);
  EXPECT_EQ(decoded_response.t2_ec_receive_us, response.t2_ec_receive_us);
  EXPECT_EQ(decoded_response.t3_ec_send_us, response.t3_ec_send_us);
}

TEST(GimbalV3Wire, RejectsMalformedFramesAfterIndependentCrcRecomputation)
{
  gimbal_v3_state_t state{};
  auto malformed_state = state_golden_vector();
  malformed_state[14] = 4u;
  update_crc(&malformed_state);
  EXPECT_FALSE(gimbal_v3_decode_state(malformed_state.data(), malformed_state.size(), &state));
  malformed_state = state_golden_vector();
  malformed_state[15] = 1u;
  update_crc(&malformed_state);
  EXPECT_FALSE(gimbal_v3_decode_state(malformed_state.data(), malformed_state.size(), &state));
  malformed_state = state_golden_vector();
  malformed_state[22] = 1u;
  update_crc(&malformed_state);
  EXPECT_FALSE(gimbal_v3_decode_state(malformed_state.data(), malformed_state.size(), &state));

  gimbal_v3_telemetry_t telemetry{};
  auto malformed_telemetry = telemetry_golden_vector();
  malformed_telemetry[36] = 0x17u;
  malformed_telemetry[37] = 0xFCu;
  update_crc(&malformed_telemetry);
  EXPECT_FALSE(gimbal_v3_decode_telemetry(malformed_telemetry.data(), malformed_telemetry.size(), &telemetry));

  gimbal_v3_sync_response_t response{};
  auto malformed_response = sync_response_golden_vector();
  malformed_response[14] = 1u;
  update_crc(&malformed_response);
  EXPECT_FALSE(gimbal_v3_decode_sync_response(malformed_response.data(), malformed_response.size(), &response));

  malformed_state = state_golden_vector();
  malformed_state[malformed_state.size() - 2u] = 0u;
  update_crc(&malformed_state);
  EXPECT_FALSE(gimbal_v3_decode_state(malformed_state.data(), malformed_state.size(), &state));
}
