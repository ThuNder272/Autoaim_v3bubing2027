#include "V3AimControl.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>

#define V3_AIM_CONTROL_PI 3.14159265358979323846f
#define V3_AIM_CONTROL_TWO_PI (2.0f * V3_AIM_CONTROL_PI)
#define V3_AIM_CONTROL_MICRO_SCALE 1000000.0f
#define V3_AIM_CONTROL_WATCHDOG_HOLD_US UINT32_C(50000)
#define V3_AIM_CONTROL_WATCHDOG_EXPIRE_US UINT32_C(150000)
#define V3_AIM_CONTROL_REFERENCE_LIMIT_US INT32_C(50000)
#define V3_HOLD_REASON_TARGET_LOSS UINT8_C(0x01)
#define V3_HOLD_REASON_WATCHDOG_STALE UINT8_C(0x02)
#define V3_HOLD_REASON_WATCHDOG_EXPIRED UINT8_C(0x04)
#define V3_HOLD_REASON_REFERENCE_TIME UINT8_C(0x08)
#define V3_HOLD_REASON_EPOCH UINT8_C(0x10)
#define V3_HOLD_REASON_YAW_LIMIT UINT8_C(0x20)
#define V3_HOLD_REASON_PITCH_LIMIT UINT8_C(0x40)

typedef struct {
  float angle_set_rad;
  float rate_feedforward_rad_s;
  float acceleration_rad_s2;
} v3_axis_reference_t;

static float clamp_symmetric(float value, float limit)
{
  if (value > limit) {
    return limit;
  }
  if (value < -limit) {
    return -limit;
  }
  return value;
}

static float clamp_reference(
  float value, float limit, bool *was_clamped)
{
  const float clamped = clamp_symmetric(value, limit);
  if (clamped != value) {
    *was_clamped = true;
  }
  return clamped;
}

static float normalized_limit(float configured_limit)
{
  float limit = fabsf(configured_limit);
  if (!isfinite(limit) || limit > 1.0f) {
    limit = 1.0f;
  }
  return limit;
}

static float wrap_yaw_error(float error_rad)
{
  if (!isfinite(error_rad)) {
    return 0.0f;
  }
  error_rad = fmodf(
    error_rad + V3_AIM_CONTROL_PI, V3_AIM_CONTROL_TWO_PI);
  if (error_rad < 0.0f) {
    error_rad += V3_AIM_CONTROL_TWO_PI;
  }
  return error_rad - V3_AIM_CONTROL_PI;
}

static int32_t modular_us_delta(uint32_t now_us, uint32_t then_us)
{
  const uint32_t raw = now_us - then_us;
  if (raw <= (uint32_t)INT32_MAX) {
    return (int32_t)raw;
  }
  return (int32_t)(-INT32_C(1) -
    (int32_t)(UINT32_MAX - raw));
}

static uint32_t receive_age_us(uint32_t now_us, uint32_t received_at_us)
{
  const int32_t delta = modular_us_delta(now_us, received_at_us);
  return delta >= 0 ? (uint32_t)delta : UINT32_MAX;
}

static bool reference_values_are_finite(
  const v3_reference_input_t *reference)
{
  return
    isfinite(reference->yaw_ref_rad) &&
    isfinite(reference->pitch_ref_rad) &&
    (!reference->velocity_valid ||
     (isfinite(reference->yaw_rate_ref_rad_s) &&
      isfinite(reference->pitch_rate_ref_rad_s))) &&
    (!reference->acceleration_valid ||
     (isfinite(reference->yaw_acc_ref_rad_s2) &&
      isfinite(reference->pitch_acc_ref_rad_s2)));
}

static void reset_axis(v3_axis_control_state_t *axis)
{
  axis->integrator = 0.0f;
  axis->previous_error = 0.0f;
  axis->derivative_initialized = false;
}

static void reset_loops(v3_aim_control_t *controller)
{
  reset_axis(&controller->yaw);
  reset_axis(&controller->pitch);
}

static bool axis_config_is_valid(
  const v3_axis_control_config_t *config)
{
  return
    isfinite(config->position_kp) &&
    isfinite(config->rate_kp) &&
    isfinite(config->rate_ki) &&
    isfinite(config->rate_kd) &&
    isfinite(config->integrator_limit) &&
    config->integrator_limit >= 0.0f &&
    isfinite(config->rate_limit_rad_s) &&
    config->rate_limit_rad_s > 0.0f &&
    isfinite(config->output_limit_normalized) &&
    config->output_limit_normalized > 0.0f &&
    config->output_limit_normalized <= 1.0f &&
    isfinite(config->acceleration_kff) &&
    isfinite(config->reference_angle_limit_rad) &&
    config->reference_angle_limit_rad > 0.0f &&
    isfinite(config->reference_rate_limit_rad_s) &&
    config->reference_rate_limit_rad_s > 0.0f &&
    isfinite(config->reference_acceleration_limit_rad_s2) &&
    config->reference_acceleration_limit_rad_s2 > 0.0f;
}

static bool control_config_is_valid(
  const v3_aim_control_config_t *config)
{
  return
    axis_config_is_valid(&config->yaw) &&
    axis_config_is_valid(&config->pitch) &&
    isfinite(config->pitch_gravity_k) &&
    isfinite(config->pitch_gravity_offset_rad) &&
    isfinite(config->fire_position_tolerance_rad) &&
    config->fire_position_tolerance_rad >= 0.0f &&
    isfinite(config->fire_rate_tolerance_rad_s) &&
    config->fire_rate_tolerance_rad_s >= 0.0f &&
    isfinite(config->minimum_dt_s) &&
    isfinite(config->maximum_dt_s) &&
    config->minimum_dt_s > 0.0f &&
    config->maximum_dt_s >= config->minimum_dt_s;
}

static bool attitude_is_finite(
  const v3_aim_world_snapshot_t *attitude)
{
  return
    isfinite(attitude->yaw_rad) &&
    isfinite(attitude->pitch_down_rad) &&
    isfinite(attitude->yaw_rate_rad_s) &&
    isfinite(attitude->pitch_rate_rad_s);
}

static bool controller_state_is_finite(
  const v3_aim_control_t *controller)
{
  return
    isfinite(controller->yaw.integrator) &&
    isfinite(controller->yaw.previous_error) &&
    isfinite(controller->pitch.integrator) &&
    isfinite(controller->pitch.previous_error) &&
    (!controller->hold_latched ||
     (isfinite(controller->hold_yaw_rad) &&
      isfinite(controller->hold_pitch_down_rad)));
}

static bool output_is_finite(
  const v3_aim_control_output_t *output)
{
  return
    isfinite(output->yaw_angle_set_rad) &&
    isfinite(output->pitch_angle_set_rad) &&
    isfinite(output->yaw_position_error_rad) &&
    isfinite(output->pitch_position_error_rad) &&
    isfinite(output->yaw_rate_feedforward_rad_s) &&
    isfinite(output->pitch_rate_feedforward_rad_s) &&
    isfinite(output->yaw_rate_request_rad_s) &&
    isfinite(output->pitch_velocity_request_rad_s) &&
    isfinite(output->yaw_rate_error_rad_s) &&
    isfinite(output->pitch_rate_error_rad_s) &&
    isfinite(output->yaw_current_request_normalized) &&
    isfinite(output->pitch_torque_request_normalized) &&
    isfinite(output->yaw_pid.p) &&
    isfinite(output->yaw_pid.i) &&
    isfinite(output->yaw_pid.d) &&
    isfinite(output->yaw_pid.feedforward) &&
    isfinite(output->pitch_pid.p) &&
    isfinite(output->pitch_pid.i) &&
    isfinite(output->pitch_pid.d) &&
    isfinite(output->pitch_pid.feedforward);
}

static int32_t float_to_i32_scaled(float value, float scale)
{
  const double scaled = (double)value * (double)scale;
  if (!isfinite(value)) {
    return 0;
  }
  if (scaled >= (double)INT32_MAX) {
    return INT32_MAX;
  }
  if (scaled <= (double)INT32_MIN) {
    return INT32_MIN;
  }
  return (int32_t)lround(scaled);
}

static int16_t float_to_i16_scaled(float value, float scale)
{
  const double scaled = (double)value * (double)scale;
  if (!isfinite(value)) {
    return 0;
  }
  if (scaled >= (double)INT16_MAX) {
    return INT16_MAX;
  }
  if (scaled <= (double)INT16_MIN) {
    return INT16_MIN;
  }
  return (int16_t)lround(scaled);
}

static uint16_t dt_to_us(float dt_s)
{
  const double dt_us = (double)dt_s * 1000000.0;
  if (!isfinite(dt_s) || dt_us <= 0.0) {
    return 0u;
  }
  if (dt_us >= (double)UINT16_MAX) {
    return UINT16_MAX;
  }
  return (uint16_t)lround(dt_us);
}

static v3_axis_reference_t evaluate_axis_reference(
  float angle_ref_rad,
  float rate_ref_rad_s,
  float acceleration_ref_rad_s2,
  float dt_ref_s,
  bool extrapolate)
{
  v3_axis_reference_t result;
  result.angle_set_rad = angle_ref_rad;
  result.rate_feedforward_rad_s = rate_ref_rad_s;
  result.acceleration_rad_s2 = acceleration_ref_rad_s2;
  if (extrapolate) {
    result.angle_set_rad +=
      rate_ref_rad_s * dt_ref_s +
      0.5f * acceleration_ref_rad_s2 * dt_ref_s * dt_ref_s;
    result.rate_feedforward_rad_s +=
      acceleration_ref_rad_s2 * dt_ref_s;
  }
  return result;
}

static float run_rate_pid(
  v3_axis_control_state_t *state,
  const v3_axis_control_config_t *config,
  float rate_error_rad_s,
  float dt_s,
  float extra_feedforward,
  v3_pid_terms_t *terms,
  bool *saturated)
{
  const float output_limit =
    normalized_limit(config->output_limit_normalized);
  const float integrator_limit = fabsf(config->integrator_limit);
  float derivative = 0.0f;
  float candidate_integrator;
  float unsaturated_output;
  float output;

  if (state->derivative_initialized) {
    derivative =
      (rate_error_rad_s - state->previous_error) / dt_s;
  }
  candidate_integrator = clamp_symmetric(
    state->integrator + config->rate_ki * rate_error_rad_s * dt_s,
    isfinite(integrator_limit) ? integrator_limit : 0.0f);

  terms->p = config->rate_kp * rate_error_rad_s;
  terms->i = candidate_integrator;
  terms->d = config->rate_kd * derivative;
  terms->feedforward = extra_feedforward;
  unsaturated_output =
    terms->p + terms->i + terms->d + terms->feedforward;
  output = clamp_symmetric(unsaturated_output, output_limit);

  *saturated = output != unsaturated_output;
  if (*saturated && rate_error_rad_s * unsaturated_output > 0.0f) {
    terms->i = state->integrator;
    unsaturated_output =
      terms->p + terms->i + terms->d + terms->feedforward;
    output = clamp_symmetric(unsaturated_output, output_limit);
  } else {
    state->integrator = candidate_integrator;
  }

  state->previous_error = rate_error_rad_s;
  state->derivative_initialized = true;
  return output;
}

static void populate_telemetry(
  v3_aim_control_t *controller,
  v3_aim_control_output_t *output,
  const v3_aim_control_limits_t *limits,
  float dt_s)
{
  const uint16_t dt_us = dt_to_us(dt_s);
  if (dt_us > controller->control_loop_dt_max_us) {
    controller->control_loop_dt_max_us = dt_us;
  }

  output->telemetry.yaw_position_error_urad =
    float_to_i32_scaled(
      output->yaw_position_error_rad, V3_AIM_CONTROL_MICRO_SCALE);
  output->telemetry.pitch_position_error_urad =
    float_to_i32_scaled(
      output->pitch_position_error_rad, V3_AIM_CONTROL_MICRO_SCALE);
  output->telemetry.yaw_rate_reference_urad_s =
    float_to_i32_scaled(
      output->yaw_rate_request_rad_s, V3_AIM_CONTROL_MICRO_SCALE);
  output->telemetry.pitch_rate_reference_urad_s =
    float_to_i32_scaled(
      output->pitch_velocity_request_rad_s, V3_AIM_CONTROL_MICRO_SCALE);
  output->telemetry.yaw_rate_error_urad_s =
    float_to_i32_scaled(
      output->yaw_rate_error_rad_s, V3_AIM_CONTROL_MICRO_SCALE);
  output->telemetry.pitch_rate_error_urad_s =
    float_to_i32_scaled(
      output->pitch_rate_error_rad_s, V3_AIM_CONTROL_MICRO_SCALE);
  output->telemetry.yaw_output_permille =
    float_to_i16_scaled(
      clamp_symmetric(
        output->yaw_current_request_normalized, 1.0f),
      1000.0f);
  output->telemetry.pitch_output_permille =
    float_to_i16_scaled(
      clamp_symmetric(
        output->pitch_torque_request_normalized, 1.0f),
      1000.0f);
  output->telemetry.yaw_encoder = limits->yaw_encoder;
  output->telemetry.pitch_motor_mdeg = float_to_i16_scaled(
    limits->pitch_motor_rad, 180000.0f / V3_AIM_CONTROL_PI);
  output->telemetry.control_loop_dt_us = dt_us;
  output->telemetry.control_loop_dt_max_us =
    controller->control_loop_dt_max_us;
  output->telemetry.rx_crc_error_count = limits->rx_crc_error_count;
  output->telemetry.rx_drop_count = limits->rx_drop_count;
  output->telemetry.yaw_saturation_count =
    controller->yaw_saturation_count;
  output->telemetry.pitch_saturation_count =
    controller->pitch_saturation_count;
}

static v3_aim_control_output_t numeric_fault_output(
  v3_aim_control_t *controller,
  const v3_reference_input_t *reference,
  const v3_aim_world_snapshot_t *attitude,
  const v3_aim_control_limits_t *limits,
  float dt_s)
{
  v3_aim_control_output_t output = {0};
  reset_loops(controller);
  controller->hold_latched = false;
  controller->previous_mode = V3_CONTROL_FAULT;
  controller->previous_watchdog_state = 0u;
  controller->previous_hold_reasons = 0u;
  controller->previous_reference_epoch =
    reference != NULL ? reference->pose_epoch : 0u;
  controller->previous_attitude_epoch =
    attitude != NULL ? attitude->pose_epoch : 0u;
  controller->initialized = true;

  output.mode = V3_CONTROL_FAULT;
  output.status_flags = V3_STATUS_LOOP_TIMING_FAULT;
  output.fault_flags = V3_CONTROL_FAULT_NUMERIC;
  if (limits != NULL) {
    populate_telemetry(controller, &output, limits, dt_s);
  }
  return output;
}

v3_aim_control_config_t v3_aim_control_default_config(void)
{
  const v3_axis_control_config_t yaw = {
    4.0f, 0.5f, 0.1f, 0.0f, 0.3f, 3.0f, 1.0f, 0.0f,
    V3_AIM_CONTROL_PI, 20.0f, 200.0f};
  const v3_axis_control_config_t pitch = {
    4.0f, 0.5f, 0.1f, 0.0f, 0.3f, 3.0f, 1.0f, 0.0f,
    0.5f * V3_AIM_CONTROL_PI, 20.0f, 200.0f};
  v3_aim_control_config_t config;
  config.yaw = yaw;
  config.pitch = pitch;
  config.pitch_gravity_k = 0.0f;
  config.pitch_gravity_offset_rad = 0.0f;
  config.fire_position_tolerance_rad = 0.01f;
  config.fire_rate_tolerance_rad_s = 0.1f;
  config.minimum_dt_s = 0.0001f;
  config.maximum_dt_s = 0.02f;
  return config;
}

void v3_aim_control_init(v3_aim_control_t *controller)
{
  const v3_aim_control_t empty = {0};
  if (controller != NULL) {
    *controller = empty;
    controller->previous_mode = V3_CONTROL_MANUAL_OR_IDLE;
  }
}

uint16_t v3_aim_control_take_dt_max_us(
  v3_aim_control_t *controller)
{
  uint16_t maximum;
  if (controller == NULL) {
    return 0u;
  }
  maximum = controller->control_loop_dt_max_us;
  controller->control_loop_dt_max_us = 0u;
  return maximum;
}

v3_reference_input_t v3_reference_input_from_mailbox(
  const v3_command_snapshot_t *snapshot, bool available)
{
  v3_reference_input_t result = {0};
  uint16_t flags;
  if (!available || snapshot == NULL) {
    return result;
  }

  flags = snapshot->reference.flags;
  result.available = true;
  result.control_enable =
    (flags & V3_REFERENCE_CONTROL_ENABLE) != 0u;
  result.target_valid =
    (flags & V3_REFERENCE_TARGET_VALID) != 0u;
  result.fire_request =
    (flags & V3_REFERENCE_FIRE_REQUEST) != 0u;
  result.velocity_valid =
    (flags & V3_REFERENCE_VELOCITY_VALID) != 0u;
  result.acceleration_valid =
    (flags & V3_REFERENCE_ACCELERATION_VALID) != 0u;
  result.time_sync_valid =
    (flags & V3_REFERENCE_TIME_SYNC_VALID) != 0u;
  result.pose_epoch = snapshot->reference.pose_epoch;
  result.sequence = snapshot->sequence;
  result.reference_time_ec_us =
    snapshot->reference.reference_time_ec_us;
  result.received_at_us = snapshot->received_at_us;
  result.yaw_ref_rad =
    (float)snapshot->reference.yaw_ref_urad * 1.0e-6f;
  result.pitch_ref_rad =
    (float)snapshot->reference.pitch_ref_urad * 1.0e-6f;
  result.yaw_rate_ref_rad_s =
    (float)snapshot->reference.yaw_vel_ref_urad_s * 1.0e-6f;
  result.pitch_rate_ref_rad_s =
    (float)snapshot->reference.pitch_vel_ref_urad_s * 1.0e-6f;
  result.yaw_acc_ref_rad_s2 =
    (float)snapshot->reference.yaw_acc_ref_urad_s2 * 1.0e-6f;
  result.pitch_acc_ref_rad_s2 =
    (float)snapshot->reference.pitch_acc_ref_urad_s2 * 1.0e-6f;
  return result;
}

v3_aim_control_output_t v3_aim_control_step(
  v3_aim_control_t *controller,
  const v3_reference_input_t *reference,
  const v3_aim_world_snapshot_t *attitude,
  const v3_aim_control_limits_t *limits,
  uint32_t now_us,
  float dt_s,
  const v3_aim_control_config_t *config)
{
  v3_aim_control_output_t output = {0};
  v3_axis_reference_t yaw_reference = {0};
  v3_axis_reference_t pitch_reference = {0};
  uint32_t age_us = UINT32_MAX;
  int32_t dt_ref_us = 0;
  uint8_t watchdog_state = 0u;
  bool epoch_mismatch = false;
  bool reference_time_fault = false;
  bool timing_valid;
  bool mode_transition;
  bool epoch_transition;
  bool watchdog_transition;
  bool hold_reason_transition;
  bool yaw_saturated = false;
  bool pitch_saturated = false;
  bool yaw_reference_clamped = false;
  bool pitch_reference_clamped = false;
  uint8_t hold_reasons = 0u;
  float yaw_acceleration_feedforward;
  float pitch_feedforward;

  output.mode = V3_CONTROL_MANUAL_OR_IDLE;
  if (controller == NULL) {
    output.mode = V3_CONTROL_FAULT;
    output.status_flags = V3_STATUS_LOOP_TIMING_FAULT;
    output.fault_flags = V3_CONTROL_FAULT_NUMERIC;
    return output;
  }
  if (reference == NULL || attitude == NULL ||
      limits == NULL || config == NULL) {
    return numeric_fault_output(
      controller, reference, attitude, limits, dt_s);
  }

  timing_valid =
    isfinite(dt_s) &&
    dt_s >= config->minimum_dt_s &&
    dt_s <= config->maximum_dt_s;
  if (!control_config_is_valid(config) ||
      !timing_valid ||
      !attitude_is_finite(attitude) ||
      !isfinite(limits->pitch_motor_rad) ||
      !reference_values_are_finite(reference) ||
      !controller_state_is_finite(controller)) {
    return numeric_fault_output(
      controller, reference, attitude, limits, dt_s);
  }
  if (attitude->valid) {
    output.status_flags |=
      V3_STATUS_IMU_VALID | V3_STATUS_ATTITUDE_VALID;
  }
  if (reference->available && reference->control_enable) {
    output.status_flags |= V3_STATUS_AUTO_ENABLED;
  }

  if (!timing_valid) {
    output.mode = V3_CONTROL_FAULT;
    output.status_flags |= V3_STATUS_LOOP_TIMING_FAULT;
  } else if (!attitude->valid) {
    output.mode = V3_CONTROL_FAULT;
  } else if (!reference->available || !reference->control_enable) {
    output.mode = V3_CONTROL_MANUAL_OR_IDLE;
  } else {
    age_us = receive_age_us(now_us, reference->received_at_us);
    if (age_us > V3_AIM_CONTROL_WATCHDOG_EXPIRE_US) {
      watchdog_state = 2u;
    } else if (age_us > V3_AIM_CONTROL_WATCHDOG_HOLD_US) {
      watchdog_state = 1u;
    }

    epoch_mismatch =
      reference->pose_epoch != attitude->pose_epoch;
    if (epoch_mismatch) {
      output.status_flags |= V3_STATUS_POSE_EPOCH_MISMATCH;
    }

    if (reference->time_sync_valid) {
      dt_ref_us = modular_us_delta(
        now_us, reference->reference_time_ec_us);
      if (dt_ref_us < -V3_AIM_CONTROL_REFERENCE_LIMIT_US ||
          dt_ref_us > V3_AIM_CONTROL_REFERENCE_LIMIT_US) {
        reference_time_fault = true;
      }
    }
    if (reference_time_fault) {
      output.status_flags |= V3_STATUS_REFERENCE_TIME_FAULT;
    }
    if (watchdog_state != 0u) {
      output.status_flags |= V3_STATUS_WATCHDOG_HOLD;
    }
    if (!reference->target_valid) {
      hold_reasons |= V3_HOLD_REASON_TARGET_LOSS;
    }
    if (watchdog_state == 1u) {
      hold_reasons |= V3_HOLD_REASON_WATCHDOG_STALE;
    } else if (watchdog_state == 2u) {
      hold_reasons |= V3_HOLD_REASON_WATCHDOG_EXPIRED;
    }
    if (reference_time_fault) {
      hold_reasons |= V3_HOLD_REASON_REFERENCE_TIME;
    }
    if (epoch_mismatch) {
      hold_reasons |= V3_HOLD_REASON_EPOCH;
    }
    if (limits->yaw_limit_active) {
      hold_reasons |= V3_HOLD_REASON_YAW_LIMIT;
    }
    if (limits->pitch_limit_active) {
      hold_reasons |= V3_HOLD_REASON_PITCH_LIMIT;
    }

    if (reference->target_valid &&
        !epoch_mismatch && !reference_time_fault &&
        watchdog_state < 2u) {
      output.status_flags |= V3_STATUS_TARGET_ACTIVE;
    }

    if (!reference->target_valid || epoch_mismatch ||
        reference_time_fault || watchdog_state != 0u ||
        limits->yaw_limit_active || limits->pitch_limit_active) {
      output.mode = V3_CONTROL_AUTO_HOLD;
    } else {
      output.mode = V3_CONTROL_AUTO_TRACK;
    }
  }

  mode_transition =
    !controller->initialized ||
    output.mode != controller->previous_mode;
  epoch_transition =
    controller->initialized &&
    (reference->pose_epoch != controller->previous_reference_epoch ||
     attitude->pose_epoch != controller->previous_attitude_epoch);
  watchdog_transition =
    controller->initialized &&
    watchdog_state != controller->previous_watchdog_state;
  hold_reason_transition =
    controller->initialized &&
    hold_reasons != controller->previous_hold_reasons;
  if (mode_transition || epoch_transition || watchdog_transition ||
      hold_reason_transition) {
    reset_loops(controller);
  }

  if (output.mode == V3_CONTROL_AUTO_HOLD && attitude->valid) {
    if (!controller->hold_latched || mode_transition || epoch_transition ||
        hold_reason_transition) {
      controller->hold_yaw_rad = attitude->yaw_rad;
      controller->hold_pitch_down_rad = attitude->pitch_down_rad;
      controller->hold_latched = true;
    }
    yaw_reference.angle_set_rad = controller->hold_yaw_rad;
    pitch_reference.angle_set_rad = controller->hold_pitch_down_rad;
  } else if (output.mode == V3_CONTROL_AUTO_TRACK) {
    const float dt_ref_s =
      (float)dt_ref_us / V3_AIM_CONTROL_MICRO_SCALE;
    float yaw_angle = clamp_reference(
      reference->yaw_ref_rad,
      config->yaw.reference_angle_limit_rad,
      &yaw_reference_clamped);
    float pitch_angle = clamp_reference(
      reference->pitch_ref_rad,
      config->pitch.reference_angle_limit_rad,
      &pitch_reference_clamped);
    float yaw_rate = reference->velocity_valid ?
      reference->yaw_rate_ref_rad_s : 0.0f;
    float pitch_rate = reference->velocity_valid ?
      reference->pitch_rate_ref_rad_s : 0.0f;
    float yaw_acceleration = reference->acceleration_valid ?
      reference->yaw_acc_ref_rad_s2 : 0.0f;
    float pitch_acceleration = reference->acceleration_valid ?
      reference->pitch_acc_ref_rad_s2 : 0.0f;

    yaw_rate = clamp_reference(
      yaw_rate,
      config->yaw.reference_rate_limit_rad_s,
      &yaw_reference_clamped);
    pitch_rate = clamp_reference(
      pitch_rate,
      config->pitch.reference_rate_limit_rad_s,
      &pitch_reference_clamped);
    yaw_acceleration = clamp_reference(
      yaw_acceleration,
      config->yaw.reference_acceleration_limit_rad_s2,
      &yaw_reference_clamped);
    pitch_acceleration = clamp_reference(
      pitch_acceleration,
      config->pitch.reference_acceleration_limit_rad_s2,
      &pitch_reference_clamped);
    controller->hold_latched = false;
    yaw_reference = evaluate_axis_reference(
      yaw_angle,
      yaw_rate,
      yaw_acceleration,
      dt_ref_s,
      reference->time_sync_valid);
    pitch_reference = evaluate_axis_reference(
      pitch_angle,
      pitch_rate,
      pitch_acceleration,
      dt_ref_s,
      reference->time_sync_valid);
    yaw_reference.angle_set_rad = clamp_reference(
      yaw_reference.angle_set_rad,
      config->yaw.reference_angle_limit_rad,
      &yaw_reference_clamped);
    pitch_reference.angle_set_rad = clamp_reference(
      pitch_reference.angle_set_rad,
      config->pitch.reference_angle_limit_rad,
      &pitch_reference_clamped);
    yaw_reference.rate_feedforward_rad_s = clamp_reference(
      yaw_reference.rate_feedforward_rad_s,
      config->yaw.reference_rate_limit_rad_s,
      &yaw_reference_clamped);
    pitch_reference.rate_feedforward_rad_s = clamp_reference(
      pitch_reference.rate_feedforward_rad_s,
      config->pitch.reference_rate_limit_rad_s,
      &pitch_reference_clamped);
  } else {
    controller->hold_latched = false;
  }

  output.yaw_angle_set_rad = yaw_reference.angle_set_rad;
  output.pitch_angle_set_rad = pitch_reference.angle_set_rad;
  output.yaw_rate_feedforward_rad_s =
    yaw_reference.rate_feedforward_rad_s;
  output.pitch_rate_feedforward_rad_s =
    pitch_reference.rate_feedforward_rad_s;

  if ((output.mode == V3_CONTROL_AUTO_TRACK ||
       output.mode == V3_CONTROL_AUTO_HOLD) &&
      timing_valid && attitude->valid) {
    const float yaw_rate_limit = fabsf(config->yaw.rate_limit_rad_s);
    const float pitch_rate_limit = fabsf(config->pitch.rate_limit_rad_s);
    float yaw_unclamped_rate;
    float pitch_unclamped_rate;
    bool yaw_rate_saturated;
    bool pitch_rate_saturated;

    output.yaw_position_error_rad = wrap_yaw_error(
      output.yaw_angle_set_rad - attitude->yaw_rad);
    output.pitch_position_error_rad =
      output.pitch_angle_set_rad - attitude->pitch_down_rad;
    yaw_unclamped_rate =
      output.yaw_rate_feedforward_rad_s +
      config->yaw.position_kp * output.yaw_position_error_rad;
    pitch_unclamped_rate =
      output.pitch_rate_feedforward_rad_s +
      config->pitch.position_kp * output.pitch_position_error_rad;
    output.yaw_rate_request_rad_s = clamp_symmetric(
      yaw_unclamped_rate,
      isfinite(yaw_rate_limit) ? yaw_rate_limit : 0.0f);
    output.pitch_velocity_request_rad_s = clamp_symmetric(
      pitch_unclamped_rate,
      isfinite(pitch_rate_limit) ? pitch_rate_limit : 0.0f);
    yaw_rate_saturated =
      output.yaw_rate_request_rad_s != yaw_unclamped_rate;
    pitch_rate_saturated =
      output.pitch_velocity_request_rad_s != pitch_unclamped_rate;
    output.yaw_rate_error_rad_s =
      output.yaw_rate_request_rad_s - attitude->yaw_rate_rad_s;
    output.pitch_rate_error_rad_s =
      output.pitch_velocity_request_rad_s -
      attitude->pitch_rate_rad_s;

    yaw_acceleration_feedforward =
      config->yaw.acceleration_kff *
      yaw_reference.acceleration_rad_s2;
    pitch_feedforward =
      config->pitch.acceleration_kff *
      pitch_reference.acceleration_rad_s2 +
      config->pitch_gravity_k *
      sinf(limits->pitch_motor_rad +
           config->pitch_gravity_offset_rad);
    if (limits->yaw_limit_active) {
      reset_axis(&controller->yaw);
    } else {
      output.yaw_current_request_normalized = run_rate_pid(
        &controller->yaw,
        &config->yaw,
        output.yaw_rate_error_rad_s,
        dt_s,
        yaw_acceleration_feedforward,
        &output.yaw_pid,
        &yaw_saturated);
    }
    if (limits->pitch_limit_active) {
      reset_axis(&controller->pitch);
    } else {
      output.pitch_torque_request_normalized = run_rate_pid(
        &controller->pitch,
        &config->pitch,
        output.pitch_rate_error_rad_s,
        dt_s,
        pitch_feedforward,
        &output.pitch_pid,
        &pitch_saturated);
    }
    yaw_saturated =
      yaw_saturated || yaw_rate_saturated || yaw_reference_clamped;
    pitch_saturated =
      pitch_saturated || pitch_rate_saturated || pitch_reference_clamped;
  }

  if (yaw_reference_clamped || pitch_reference_clamped) {
    output.fault_flags |= V3_CONTROL_FAULT_REFERENCE_CLAMPED;
  }

  if (!output_is_finite(&output) ||
      !controller_state_is_finite(controller)) {
    return numeric_fault_output(
      controller, reference, attitude, limits, dt_s);
  }

  if (yaw_saturated) {
    output.status_flags |= V3_STATUS_YAW_SATURATED;
    controller->yaw_saturation_count++;
  }
  if (pitch_saturated) {
    output.status_flags |= V3_STATUS_PITCH_SATURATED;
    controller->pitch_saturation_count++;
  }
  if (limits->yaw_limit_active || limits->pitch_limit_active) {
    output.status_flags |= V3_STATUS_MECHANICAL_LIMIT;
  }

  if (output.mode == V3_CONTROL_AUTO_TRACK &&
      reference->fire_request &&
      reference->time_sync_valid &&
      limits->safety_fire_permitted &&
      (output.status_flags & (
        V3_STATUS_WATCHDOG_HOLD |
        V3_STATUS_YAW_SATURATED |
        V3_STATUS_PITCH_SATURATED |
        V3_STATUS_POSE_EPOCH_MISMATCH |
        V3_STATUS_MECHANICAL_LIMIT |
        V3_STATUS_LOOP_TIMING_FAULT |
        V3_STATUS_REFERENCE_TIME_FAULT)) == 0u &&
      fabsf(output.yaw_position_error_rad) <=
        fabsf(config->fire_position_tolerance_rad) &&
      fabsf(output.pitch_position_error_rad) <=
        fabsf(config->fire_position_tolerance_rad) &&
      fabsf(output.yaw_rate_error_rad_s) <=
        fabsf(config->fire_rate_tolerance_rad_s) &&
      fabsf(output.pitch_rate_error_rad_s) <=
        fabsf(config->fire_rate_tolerance_rad_s)) {
    output.fire_output = true;
    output.status_flags |= V3_STATUS_FIRE_OUTPUT;
  }

  populate_telemetry(controller, &output, limits, dt_s);
  controller->previous_mode = output.mode;
  controller->previous_watchdog_state = watchdog_state;
  controller->previous_hold_reasons = hold_reasons;
  controller->previous_reference_epoch = reference->pose_epoch;
  controller->previous_attitude_epoch = attitude->pose_epoch;
  controller->initialized = true;
  return output;
}

float v3_yaw_axis_rate_to_motor_rpm(
  float axis_rate_rad_s, float motor_to_axis_ratio)
{
  return axis_rate_rad_s * motor_to_axis_ratio *
    60.0f / V3_AIM_CONTROL_TWO_PI;
}

float v3_yaw_normalized_to_motor_current(
  float normalized_current, float maximum_motor_current)
{
  return clamp_symmetric(normalized_current, 1.0f) *
    maximum_motor_current;
}

float v3_pitch_axis_rate_to_dm_velocity(
  float axis_rate_rad_s, float motor_to_axis_ratio)
{
  return axis_rate_rad_s * motor_to_axis_ratio;
}

float v3_pitch_normalized_to_dm_torque(
  float normalized_torque, float maximum_motor_torque)
{
  return clamp_symmetric(normalized_torque, 1.0f) *
    maximum_motor_torque;
}
