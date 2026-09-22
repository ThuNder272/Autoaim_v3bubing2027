#include "app/v3_command_publisher.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <utility>

namespace sf2
{
namespace app
{
namespace
{
constexpr auto kTransactionSafetyMargin = std::chrono::milliseconds(20);

bool same_setpoint(
  const protocol::GimbalReference & desired,
  const protocol::GimbalReference & acknowledged,
  const std::optional<std::uint32_t> expected_reference_time)
{
  constexpr double kWireTolerance = 1.1e-6;
  if (!expected_reference_time ||
      acknowledged.reference_time_ec_us != *expected_reference_time ||
      desired.pose_epoch != acknowledged.pose_epoch ||
      desired.target_valid != acknowledged.target_valid ||
      desired.velocity_valid != acknowledged.velocity_valid ||
      desired.acceleration_valid != acknowledged.acceleration_valid ||
      std::abs(std::remainder(
        desired.yaw_rad - acknowledged.yaw_rad, 2.0 * std::numbers::pi)) >
      kWireTolerance ||
      std::abs(desired.pitch_down_rad - acknowledged.pitch_down_rad) >
      kWireTolerance)
  {
    return false;
  }
  if (desired.velocity_valid &&
      (std::abs(desired.yaw_rate_rad_s - acknowledged.yaw_rate_rad_s) >
      kWireTolerance ||
      std::abs(
        desired.pitch_down_rate_rad_s - acknowledged.pitch_down_rate_rad_s) >
      kWireTolerance))
  {
    return false;
  }
  return !desired.acceleration_valid ||
         (std::abs(
            desired.yaw_acceleration_rad_s2 -
            acknowledged.yaw_acceleration_rad_s2) <= kWireTolerance &&
          std::abs(
            desired.pitch_down_acceleration_rad_s2 -
            acknowledged.pitch_down_acceleration_rad_s2) <= kWireTolerance);
}
}

V3CommandPublisher::V3CommandPublisher(
  io::GimbalV3Link & link, tracking::FireController & fire_controller,
  const bool control_enable, const std::chrono::milliseconds publish_interval,
  const bool autostart, const std::chrono::milliseconds state_timeout,
  const std::chrono::milliseconds snapshot_timeout,
  std::function<void()> pre_send_hook, const std::size_t record_capacity)
: link_(link),
  fire_controller_(fire_controller),
  control_enable_(control_enable),
  publish_interval_(publish_interval),
  state_timeout_(state_timeout),
  snapshot_timeout_(snapshot_timeout),
  pre_send_hook_(std::move(pre_send_hook)),
  record_capacity_(std::max<std::size_t>(1, record_capacity))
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
  std::lock_guard<std::mutex> publish_lock(publish_mutex_);
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  const auto generation = snapshot_generation_.fetch_add(1) + 1;
  snapshot_ = StoredSnapshot{snapshot, std::chrono::steady_clock::now(), generation};
  invalidate_fire_readiness();
}

void V3CommandPublisher::clear()
{
  std::lock_guard<std::mutex> publish_lock(publish_mutex_);
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  snapshot_generation_.fetch_add(1);
  snapshot_.reset();
  invalidate_fire_readiness();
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
  return publish_once_impl(true);
}

V3PublishRecord V3CommandPublisher::publish_once_impl(const bool enforce_rate_limit)
{
  std::lock_guard<std::mutex> publish_lock(publish_mutex_);
  const auto started = std::chrono::steady_clock::now();
  std::optional<StoredSnapshot> snapshot;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot = snapshot_;
  }

  V3PublishRecord record;
  record.transaction_sequence = next_transaction_sequence_++;
  const auto state_before = link_.latest_state_sample();
  record.state_sample = state_before;
  record.clock_offset_us = link_.clock_offset_us();
  record.clock_rtt_us = link_.clock_rtt_us();

  const bool snapshot_current =
    snapshot && started >= snapshot->updated_at &&
    started + kTransactionSafetyMargin <=
    snapshot->updated_at + snapshot_timeout_ &&
    snapshot->generation == snapshot_generation_.load();
  protocol::GimbalReference reference;
  std::uint32_t reference_time_us = vision_now_us();
  int target_id = -1;
  bool fail_safe = !snapshot_current;
  if (snapshot_current) {
    reference = snapshot->value.reference;
    reference_time_us = snapshot->value.vision_time_us;
    target_id = snapshot->value.target_id;
  } else {
    invalidate_fire_readiness();
    reference.target_valid = false;
    reference.fire_request = false;
    reference.control_enable = false;
  }

  if (!reference.target_valid && state_before.has_value()) {
    const bool state_fresh =
      started >= state_before->received_at &&
      started - state_before->received_at <= state_timeout_;
    if (state_fresh && state_before->state.attitude_valid) {
      reference.pose_epoch = state_before->state.pose_epoch;
      reference.yaw_rad = state_before->state.yaw_rad;
      reference.pitch_down_rad = state_before->state.pitch_down_rad;
      reference.control_enable = control_enable_;
      reference_time_us = vision_now_us();
    }
  }

  const auto acknowledged_before = acknowledged_command(state_before);
  const auto expected_reference_time = link_.ec_time_for(reference_time_us);
  bool fire_safe = false;
  if (acknowledged_before && state_before) {
    tracking::V3FireInput safety_input;
    safety_input.reference = acknowledged_before->reference;
    safety_input.state = state_before->state;
    safety_input.state_sequence = state_before->sequence;
    safety_input.command_sequence = acknowledged_before->sequence;
    safety_input.state_received_at = state_before->received_at;
    safety_input.clock_sync_valid = link_.clock_sync_valid();
    safety_input.reference_sent = true;
    safety_input.target_id = acknowledged_before->target_id;
    fire_safe =
      fire_controller_.v3_fire_safe(
        safety_input, started + kTransactionSafetyMargin) &&
      acknowledged_before->target_id == target_id &&
      same_setpoint(
        reference, acknowledged_before->reference, expected_reference_time);
  }
  reference.control_enable = control_enable_ && reference.control_enable;
  reference.fire_request =
    !fail_safe && reference.control_enable && fire_request_next_ && fire_safe;

  const auto generation = snapshot ? snapshot->generation : snapshot_generation_.load();
  const auto valid_until =
    snapshot_current ?
    snapshot->updated_at + snapshot_timeout_ - kTransactionSafetyMargin :
    std::chrono::steady_clock::time_point::max();
  const auto still_valid = [this, generation, valid_until] {
      return snapshot_generation_.load() == generation &&
             std::chrono::steady_clock::now() <= valid_until;
    };
  if (pre_send_hook_) {
    pre_send_hook_();
  }
  const auto send_result =
    link_.send_checked(reference, reference_time_us, still_valid, enforce_rate_limit);
  record.reference_sent = send_result.sent();
  record.send_status = send_result.status;
  if (send_result.sent()) {
    record.sent_reference = send_result.reference;
    record.command_sequence = send_result.sequence;
    record.clock_offset_us = send_result.clock_offset_us;
    record.clock_rtt_us = send_result.clock_rtt_us;
    sent_commands_.push_back({send_result.sequence, send_result.reference, target_id});
    if (sent_commands_.size() > 256) {
      sent_commands_.pop_front();
    }
  }

  const auto completed_at = std::chrono::steady_clock::now();
  const auto state_after = link_.latest_state_sample();
  record.state_sample = state_after;
  record.telemetry = link_.latest_telemetry();
  tracking::V3FireInput evidence;
  if (state_after) {
    evidence.state = state_after->state;
    evidence.state_sequence = state_after->sequence;
    evidence.state_received_at = state_after->received_at;
  }
  evidence.clock_sync_valid = link_.clock_sync_valid();
  evidence.reference_sent = send_result.sent();
  if (send_result.sent()) {
    const auto acknowledged_after = acknowledged_command(state_after);
    const auto command =
      acknowledged_after.value_or(SentCommand{
          send_result.sequence, send_result.reference, target_id});
    evidence.reference = command.reference;
    evidence.command_sequence = command.sequence;
    evidence.target_id = command.target_id;
  } else {
    evidence.reference = send_result.reference;
    evidence.target_id = target_id;
  }
  record.fire_decision = fire_controller_.decide_v3(evidence, completed_at);
  fire_request_next_ =
    send_result.sent() && send_result.reference.time_sync_valid &&
    record.fire_decision.fire;

  record.send_ms =
    std::chrono::duration<double, std::milli>(completed_at - started).count();
  store_record(record);
  return record;
}

std::optional<V3CommandPublisher::SentCommand>
V3CommandPublisher::acknowledged_command(
  const std::optional<io::GimbalV3StateSample> & state) const
{
  if (!state) {
    return std::nullopt;
  }
  for (auto iterator = sent_commands_.rbegin(); iterator != sent_commands_.rend(); ++iterator) {
    if (iterator->sequence == state->state.last_command_sequence &&
        iterator->reference.reference_time_ec_us ==
        state->state.echo_reference_time_ec_us)
    {
      return *iterator;
    }
  }
  return std::nullopt;
}

void V3CommandPublisher::invalidate_fire_readiness()
{
  fire_request_next_ = false;
  sent_commands_.clear();
  fire_controller_.reset_v3();
}

void V3CommandPublisher::store_record(V3PublishRecord & record)
{
  std::lock_guard<std::mutex> lock(record_mutex_);
  if (records_.size() >= record_capacity_) {
    records_.pop_front();
    ++dropped_record_count_;
  }
  record.dropped_events_total = dropped_record_count_;
  latest_record_ = record;
  records_.push_back(record);
}

V3PublishRecord V3CommandPublisher::latest_record() const
{
  std::lock_guard<std::mutex> lock(record_mutex_);
  return latest_record_;
}

std::vector<V3PublishRecord> V3CommandPublisher::drain_records()
{
  std::lock_guard<std::mutex> lock(record_mutex_);
  std::vector<V3PublishRecord> records(
    std::make_move_iterator(records_.begin()),
    std::make_move_iterator(records_.end()));
  records_.clear();
  return records;
}

std::vector<V3PublishRecord> V3CommandPublisher::stop_and_drain_records()
{
  stop();
  return drain_records();
}

std::uint64_t V3CommandPublisher::dropped_record_count() const
{
  std::lock_guard<std::mutex> lock(record_mutex_);
  return dropped_record_count_;
}

void V3CommandPublisher::run()
{
  auto next_deadline = std::chrono::steady_clock::now();
  while (!stop_.load()) {
    publish_once_impl(false);
    next_deadline += publish_interval_;
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_deadline) {
      const auto periods =
        (now - next_deadline) / publish_interval_ + 1;
      next_deadline += periods * publish_interval_;
    }
    std::this_thread::sleep_until(next_deadline);
  }
}

void populate_v3_debug(DebugFrameState & debug, const V3PublishRecord & record)
{
  clear_v3_transaction_debug(debug);
  debug.v3_event_new = true;
  debug.v3_transaction_sequence = record.transaction_sequence;
  debug.v3_dropped_events_total = record.dropped_events_total;
  debug.v3_send_status = static_cast<int>(record.send_status);
  debug.v3_reference_sent = record.reference_sent;
  if (record.reference_sent && record.sent_reference) {
    debug.v3_pose_epoch = record.sent_reference->pose_epoch;
    debug.v3_reference_time_ec_us = record.sent_reference->reference_time_ec_us;
    debug.v3_command_sequence = record.command_sequence;
    debug.v3_yaw_ref_rad = record.sent_reference->yaw_rad;
    debug.v3_pitch_ref_rad = record.sent_reference->pitch_down_rad;
    debug.v3_yaw_rate_ref_rad_s = record.sent_reference->yaw_rate_rad_s;
    debug.v3_pitch_rate_ref_rad_s = record.sent_reference->pitch_down_rate_rad_s;
    if (record.state_sample) {
      debug.v3_yaw_error_rad = std::remainder(
        record.sent_reference->yaw_rad - record.state_sample->state.yaw_rad,
        2.0 * std::numbers::pi);
      debug.v3_pitch_error_rad =
        record.sent_reference->pitch_down_rad -
        record.state_sample->state.pitch_down_rad;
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

void clear_v3_transaction_debug(DebugFrameState & debug)
{
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  debug.v3_event_new = false;
  debug.v3_transaction_sequence = 0;
  debug.v3_dropped_events_total = 0;
  debug.v3_send_status = -1;
  debug.v3_reference_sent = false;
  debug.v3_pose_epoch = invalid;
  debug.v3_reference_time_ec_us = invalid;
  debug.v3_command_sequence = invalid;
  debug.v3_yaw_ref_rad = invalid;
  debug.v3_pitch_ref_rad = invalid;
  debug.v3_yaw_rate_ref_rad_s = invalid;
  debug.v3_pitch_rate_ref_rad_s = invalid;
  debug.v3_yaw_error_rad = invalid;
  debug.v3_pitch_error_rad = invalid;
  debug.fire = false;
}

}  // namespace app
}  // namespace sf2
