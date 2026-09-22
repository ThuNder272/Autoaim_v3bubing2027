#include "app/v3_command_publisher.hpp"

#include <cmath>
#include <limits>

namespace sf2
{
namespace app
{

V3CommandPublisher::V3CommandPublisher(
  io::GimbalV3Link & link, tracking::FireController & fire_controller,
  const bool control_enable, const std::chrono::milliseconds publish_interval,
  const bool autostart, const std::chrono::milliseconds state_timeout)
: link_(link),
  fire_controller_(fire_controller),
  control_enable_(control_enable),
  publish_interval_(publish_interval),
  state_timeout_(state_timeout)
{
  if (autostart) {
    start();
  }
}

V3CommandPublisher::~V3CommandPublisher()
{
  stop();
}

void V3CommandPublisher::update(const V3CommandSnapshot & snapshot)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  snapshot_ = snapshot;
}

void V3CommandPublisher::clear()
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  snapshot_.reset();
}

void V3CommandPublisher::start()
{
  if (!stop_.exchange(false)) {
    return;
  }
  thread_ = std::thread(&V3CommandPublisher::run, this);
}

void V3CommandPublisher::stop()
{
  stop_.store(true);
  if (thread_.joinable()) {
    thread_.join();
  }
}

std::uint32_t V3CommandPublisher::vision_now_us()
{
  return static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}

V3PublishRecord V3CommandPublisher::publish_once()
{
  std::lock_guard<std::mutex> publish_lock(publish_mutex_);
  const auto started = std::chrono::steady_clock::now();
  std::optional<V3CommandSnapshot> snapshot;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot = snapshot_;
  }

  V3PublishRecord record;
  auto state_sample = link_.latest_state_sample();
  record.state_sample = state_sample;
  record.telemetry = link_.latest_telemetry();
  record.clock_offset_us = link_.clock_offset_us();
  record.clock_rtt_us = link_.clock_rtt_us();

  if (!snapshot.has_value()) {
    tracking::V3FireInput missing;
    record.fire_decision = fire_controller_.decide_v3(missing, started);
    fire_request_next_ = false;
  } else {
    auto reference = snapshot->reference;
    auto reference_time_us = snapshot->vision_time_us;
    if (!reference.target_valid && state_sample.has_value()) {
      const bool state_fresh =
        started >= state_sample->received_at &&
        started - state_sample->received_at <= state_timeout_;
      if (state_fresh && state_sample->state.attitude_valid) {
        reference.pose_epoch = state_sample->state.pose_epoch;
        reference.yaw_rad = state_sample->state.yaw_rad;
        reference.pitch_down_rad = state_sample->state.pitch_down_rad;
        reference_time_us = vision_now_us();
      }
    }

    tracking::V3FireInput input;
    input.reference = reference;
    if (state_sample) {
      input.state = state_sample->state;
      input.state_sequence = state_sample->sequence;
      input.state_received_at = state_sample->received_at;
    }
    input.clock_sync_valid = link_.clock_sync_valid();
    input.target_id = snapshot->target_id;
    const bool fire_safe = fire_controller_.v3_fire_safe(input, started);
    reference.control_enable = control_enable_ && reference.control_enable;
    reference.fire_request =
      reference.control_enable && fire_request_next_ && fire_safe;

    const auto send_result = link_.send_checked(reference, reference_time_us);
    record.reference_sent = send_result.sent();
    record.send_status = send_result.status;
    if (send_result.sent()) {
      record.sent_reference = send_result.reference;
      record.command_sequence = send_result.sequence;
      record.clock_offset_us = send_result.clock_offset_us;
      record.clock_rtt_us = send_result.clock_rtt_us;
    }

    input.reference = send_result.reference;
    input.clock_sync_valid = send_result.reference.time_sync_valid;
    input.reference_sent = send_result.sent();
    record.fire_decision = fire_controller_.decide_v3(input, std::chrono::steady_clock::now());
    fire_request_next_ =
      send_result.sent() && send_result.reference.time_sync_valid &&
      record.fire_decision.fire;
  }

  record.send_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  {
    std::lock_guard<std::mutex> lock(record_mutex_);
    latest_record_ = record;
  }
  return record;
}

V3PublishRecord V3CommandPublisher::latest_record() const
{
  std::lock_guard<std::mutex> lock(record_mutex_);
  return latest_record_;
}

void V3CommandPublisher::run()
{
  while (!stop_.load()) {
    publish_once();
    const auto wake_at = std::chrono::steady_clock::now() + publish_interval_;
    std::this_thread::sleep_until(wake_at);
  }
}

void populate_v3_debug(DebugFrameState & debug, const V3PublishRecord & record)
{
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  debug.v3_reference_sent = record.reference_sent;
  debug.v3_pose_epoch = invalid;
  debug.v3_reference_time_ec_us = invalid;
  debug.v3_command_sequence = invalid;
  debug.v3_yaw_ref_rad = invalid;
  debug.v3_pitch_ref_rad = invalid;
  debug.v3_yaw_rate_ref_rad_s = invalid;
  debug.v3_pitch_rate_ref_rad_s = invalid;
  debug.v3_yaw_error_rad = invalid;
  debug.v3_pitch_error_rad = invalid;
  if (record.reference_sent && record.sent_reference) {
    debug.v3_pose_epoch = record.sent_reference->pose_epoch;
    debug.v3_reference_time_ec_us = record.sent_reference->reference_time_ec_us;
    debug.v3_command_sequence = record.command_sequence;
    debug.v3_yaw_ref_rad = record.sent_reference->yaw_rad;
    debug.v3_pitch_ref_rad = record.sent_reference->pitch_down_rad;
    debug.v3_yaw_rate_ref_rad_s = record.sent_reference->yaw_rate_rad_s;
    debug.v3_pitch_rate_ref_rad_s = record.sent_reference->pitch_down_rate_rad_s;
    if (record.state_sample) {
      debug.v3_yaw_error_rad = record.fire_decision.yaw_error_rad;
      debug.v3_pitch_error_rad = record.fire_decision.pitch_error_rad;
    }
  }
  if (record.state_sample) {
    const auto & state = record.state_sample->state;
    debug.v3_yaw_actual_rad = state.yaw_rad;
    debug.v3_pitch_actual_rad = state.pitch_down_rad;
    debug.v3_yaw_rate_actual_rad_s = state.yaw_rate_rad_s;
    debug.v3_pitch_rate_actual_rad_s = state.pitch_down_rate_rad_s;
    debug.v3_command_age_ms = state.command_age_ms;
    debug.v3_status_flags = state.status_flags;
  }
  if (record.telemetry) {
    debug.v3_yaw_output_permille = record.telemetry->yaw_output_fraction * 1000.0;
    debug.v3_pitch_output_permille =
      record.telemetry->pitch_down_output_fraction * 1000.0;
  }
  debug.v3_clock_offset_us = record.clock_offset_us;
  debug.v3_clock_rtt_us = record.clock_rtt_us;
  debug.uart_send_ms = record.send_ms;
  debug.fire_state = tracking::FireController::state_name(record.fire_decision.state);
  debug.fire_block_reason = record.fire_decision.block_reason;
  debug.fire_enabled = record.fire_decision.enabled;
  debug.fire_yaw_error_deg = record.fire_decision.yaw_error_deg;
  debug.fire_pitch_error_deg = record.fire_decision.pitch_error_deg;
  debug.fire_stable_count = record.fire_decision.stable_count;
  debug.fire = record.sent_reference && record.sent_reference->fire_request;
}

}  // namespace app
}  // namespace sf2
