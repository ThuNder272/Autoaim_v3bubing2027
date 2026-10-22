#include "io/gimbal_v3_lite_runtime_link.hpp"

#include <algorithm>
#include <cmath>

namespace sf2::io
{

GimbalV3LiteRuntimeLink::GimbalV3LiteRuntimeLink(
  const std::string & device, const int baud, const bool invert_yaw)
: lite_(std::make_unique<GimbalV3LiteLink>(device, baud)),
  invert_yaw_(invert_yaw)
{
}

GimbalV3LiteRuntimeLink::~GimbalV3LiteRuntimeLink() = default;

protocol::GimbalState GimbalV3LiteRuntimeLink::convert_state(
  const protocol::GimbalPoseState & source)
{
  protocol::GimbalState state;
  state.pose_epoch = source.pose_epoch;
  state.control_mode = source.control_mode;
  state.last_command_sequence = source.ack_command_sequence;
  state.command_age_ms = source.command_age_ms;
  state.attitude = source.attitude;
  state.raw_attitude_norm = source.raw_attitude_norm;
  state.attitude_valid = source.attitude_valid;
  state.status_flags = source.status_flags;
  state.yaw_rad = source.yaw_rad;
  state.pitch_down_rad = source.pitch_down_rad;
  state.yaw_rate_rad_s = source.yaw_rate_rad_s;
  state.pitch_down_rate_rad_s = source.pitch_down_rate_rad_s;
  return state;
}

GimbalV3StateSample GimbalV3LiteRuntimeLink::convert_sample(
  const GimbalV3LiteStateSample & source)
{
  return {
    convert_state(source.state),
    static_cast<std::uint16_t>(source.state.sample_time_ec_us),
    source.vision_time_us, source.received_at};
}

GimbalV3SendResult GimbalV3LiteRuntimeLink::send_checked(
  protocol::GimbalReference reference, const std::uint32_t vision_time_us,
  const std::function<bool()> & still_valid, const bool enforce_rate_limit)
{
  protocol::AbsoluteAimCommand command;
  command.control_enable = reference.control_enable;
  command.target_valid = reference.target_valid;
  command.fire_request = reference.fire_request;
  command.yaw_rad = invert_yaw_ ? -reference.yaw_rad : reference.yaw_rad;
  command.pitch_down_rad = reference.pitch_down_rad;
  const auto result =
    lite_->send_checked(command, vision_time_us, still_valid, enforce_rate_limit);
  reference.pose_epoch = result.command.pose_epoch;
  reference.reference_time_ec_us = result.command.reference_time_ec_us;
  reference.time_sync_valid = result.command.reference_time_valid;
  const auto status =
    result.status == GimbalV3LiteSendStatus::sent ? GimbalV3SendStatus::sent :
    result.status == GimbalV3LiteSendStatus::rate_limited ? GimbalV3SendStatus::rate_limited :
    result.status == GimbalV3LiteSendStatus::canceled ? GimbalV3SendStatus::canceled :
    result.status == GimbalV3LiteSendStatus::unavailable ? GimbalV3SendStatus::unavailable :
    GimbalV3SendStatus::failed;
  return {
    status, reference, result.command.sequence,
    lite_->clock_offset_us(), lite_->clock_rtt_us()};
}

bool GimbalV3LiteRuntimeLink::send(
  protocol::GimbalReference reference, const std::uint32_t vision_time_us)
{
  return send_checked(reference, vision_time_us).sent();
}

std::optional<GimbalV3Pose> GimbalV3LiteRuntimeLink::pose_at(
  const std::uint32_t vision_time_us) const
{
  const auto pose = lite_->pose_at(vision_time_us);
  if (!pose) return std::nullopt;
  const auto & q = pose->attitude;
  const double yaw = std::atan2(
    2.0 * (q.w() * q.z() + q.x() * q.y()),
    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
  const double pitch = -std::asin(std::clamp(
    2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0));
  return GimbalV3Pose{
    pose->pose_epoch, pose->vision_time_us, pose->attitude,
    yaw, pitch, pose->yaw_rate_rad_s, pose->pitch_down_rate_rad_s, pose->received_at,
    pose->clock_generation, pose->interpolated};
}

std::optional<protocol::GimbalState> GimbalV3LiteRuntimeLink::latest_state() const
{
  const auto sample = lite_->latest_state_sample();
  return sample ? std::optional<protocol::GimbalState>(convert_state(sample->state)) :
    std::nullopt;
}

std::optional<GimbalV3StateSample>
GimbalV3LiteRuntimeLink::latest_state_sample() const
{
  const auto sample = lite_->latest_state_sample();
  return sample ? std::optional<GimbalV3StateSample>(convert_sample(*sample)) : std::nullopt;
}

std::optional<GimbalV3StateSample>
GimbalV3LiteRuntimeLink::latest_tracking_sample() const
{
  return latest_state_sample();
}

std::optional<protocol::ControlTelemetry>
GimbalV3LiteRuntimeLink::latest_telemetry() const
{
  return std::nullopt;
}

std::optional<GimbalV3TelemetrySample>
GimbalV3LiteRuntimeLink::latest_telemetry_sample() const
{
  return std::nullopt;
}

bool GimbalV3LiteRuntimeLink::state_fresh() const {return lite_->state_fresh();}
bool GimbalV3LiteRuntimeLink::clock_sync_valid() const
{
  return lite_->clock_sync_valid();
}
std::uint64_t GimbalV3LiteRuntimeLink::clock_sync_generation() const
{
  return lite_->clock_sync_generation();
}
std::int64_t GimbalV3LiteRuntimeLink::clock_sync_remaining_us() const
{
  return lite_->clock_sync_remaining_us();
}
std::optional<std::uint32_t> GimbalV3LiteRuntimeLink::ec_time_for(
  const std::uint32_t time) const
{
  return lite_->ec_time_for(time);
}
double GimbalV3LiteRuntimeLink::clock_offset_us() const
{
  return lite_->clock_offset_us();
}
double GimbalV3LiteRuntimeLink::clock_rtt_us() const
{
  return lite_->clock_rtt_us();
}

GimbalV3LiteRuntimeCounters GimbalV3LiteRuntimeLink::counters() const
{
  const auto source = lite_->counters();
  GimbalV3LiteRuntimeCounters output;
  output.rx_bytes = source.rx_bytes;
  output.tx_bytes = source.tx_bytes;
  output.reference_frames = source.command_frames;
  output.sync_requests = source.sync_requests;
  output.sync_responses = source.sync_responses;
  output.state_frames = source.pose_frames;
  output.invalid_state_frames = source.invalid_pose_frames;
  output.duplicate_state_frames = source.duplicate_pose_frames;
  output.reordered_state_frames = source.reordered_pose_frames;
  output.parser_crc_errors = source.crc_errors;
  output.parser_version_errors = source.type_errors;
  output.rate_limited_references = source.rate_limited_commands;
  output.write_errors = source.write_errors;
  output.read_errors = source.read_errors;
  output.last_error = source.last_error;
  return output;
}

void GimbalV3LiteRuntimeLink::stop_reader() {lite_->stop_reader();}

}  // namespace sf2::io
