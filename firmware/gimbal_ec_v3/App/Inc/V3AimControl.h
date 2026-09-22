#ifndef V3_AIM_CONTROL_H
#define V3_AIM_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "V3AimWorld.h"
#include "V3CommandMailbox.h"
#include "gimbal_v3_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

#define V3_REFERENCE_CONTROL_ENABLE UINT16_C(0x0001)
#define V3_REFERENCE_TARGET_VALID UINT16_C(0x0002)
#define V3_REFERENCE_FIRE_REQUEST UINT16_C(0x0004)
#define V3_REFERENCE_VELOCITY_VALID UINT16_C(0x0008)
#define V3_REFERENCE_ACCELERATION_VALID UINT16_C(0x0010)
#define V3_REFERENCE_TIME_SYNC_VALID UINT16_C(0x0020)

#define V3_STATUS_IMU_VALID UINT16_C(0x0001)
#define V3_STATUS_ATTITUDE_VALID UINT16_C(0x0002)
#define V3_STATUS_AUTO_ENABLED UINT16_C(0x0004)
#define V3_STATUS_TARGET_ACTIVE UINT16_C(0x0008)
#define V3_STATUS_WATCHDOG_HOLD UINT16_C(0x0010)
#define V3_STATUS_YAW_SATURATED UINT16_C(0x0020)
#define V3_STATUS_PITCH_SATURATED UINT16_C(0x0040)
#define V3_STATUS_FIRE_OUTPUT UINT16_C(0x0080)
#define V3_STATUS_POSE_EPOCH_MISMATCH UINT16_C(0x0100)
#define V3_STATUS_SEQUENCE_FAULT UINT16_C(0x0200)
#define V3_STATUS_MECHANICAL_LIMIT UINT16_C(0x0400)
#define V3_STATUS_LOOP_TIMING_FAULT UINT16_C(0x0800)
#define V3_STATUS_REFERENCE_TIME_FAULT UINT16_C(0x1000)

/* Controller-local diagnostics; 0x81 status bits 13..15 remain reserved. */
#define V3_CONTROL_FAULT_NUMERIC UINT16_C(0x0001)
#define V3_CONTROL_FAULT_REFERENCE_CLAMPED UINT16_C(0x0002)

typedef enum {
  V3_CONTROL_MANUAL_OR_IDLE = GIMBAL_V3_CONTROL_MODE_MANUAL_OR_IDLE,
  V3_CONTROL_AUTO_HOLD = GIMBAL_V3_CONTROL_MODE_AUTO_HOLD,
  V3_CONTROL_AUTO_TRACK = GIMBAL_V3_CONTROL_MODE_AUTO_TRACK,
  V3_CONTROL_FAULT = GIMBAL_V3_CONTROL_MODE_FAULT
} v3_control_mode_t;

typedef struct {
  bool available;
  bool control_enable;
  bool target_valid;
  bool fire_request;
  bool velocity_valid;
  bool acceleration_valid;
  bool time_sync_valid;
  uint16_t pose_epoch;
  uint16_t sequence;
  uint32_t reference_time_ec_us;
  uint32_t received_at_us;
  float yaw_ref_rad;
  float pitch_ref_rad;
  float yaw_rate_ref_rad_s;
  float pitch_rate_ref_rad_s;
  float yaw_acc_ref_rad_s2;
  float pitch_acc_ref_rad_s2;
} v3_reference_input_t;

typedef struct {
  float position_kp;
  float rate_kp;
  float rate_ki;
  float rate_kd;
  float integrator_limit;
  float rate_limit_rad_s;
  float output_limit_normalized;
  float acceleration_kff;
  float reference_angle_limit_rad;
  float reference_rate_limit_rad_s;
  float reference_acceleration_limit_rad_s2;
} v3_axis_control_config_t;

typedef struct {
  v3_axis_control_config_t yaw;
  v3_axis_control_config_t pitch;
  float pitch_gravity_k;
  float pitch_gravity_offset_rad;
  float fire_position_tolerance_rad;
  float fire_rate_tolerance_rad_s;
  float minimum_dt_s;
  float maximum_dt_s;
} v3_aim_control_config_t;

typedef struct {
  /*
   * The current hardware boundary reports non-directional limit switches.
   * While active, the controller therefore fails safe by holding both axes
   * and resetting/skipping PID state on the affected axis.
   */
  bool yaw_limit_active;
  bool pitch_limit_active;
  bool safety_fire_permitted;
  float pitch_motor_rad;
  uint16_t yaw_encoder;
  uint16_t rx_crc_error_count;
  uint16_t rx_drop_count;
} v3_aim_control_limits_t;

typedef struct {
  float p;
  float i;
  float d;
  float feedforward;
} v3_pid_terms_t;

typedef struct {
  float integrator;
  float previous_error;
  bool derivative_initialized;
} v3_axis_control_state_t;

typedef struct {
  v3_axis_control_state_t yaw;
  v3_axis_control_state_t pitch;
  float hold_yaw_rad;
  float hold_pitch_down_rad;
  uint16_t previous_reference_epoch;
  uint16_t previous_attitude_epoch;
  uint16_t yaw_saturation_count;
  uint16_t pitch_saturation_count;
  uint16_t control_loop_dt_max_us;
  v3_control_mode_t previous_mode;
  uint8_t previous_watchdog_state;
  uint8_t previous_hold_reasons;
  bool hold_latched;
  bool initialized;
} v3_aim_control_t;

typedef struct {
  v3_control_mode_t mode;
  uint16_t status_flags;
  uint16_t fault_flags;
  bool fire_output;
  float yaw_angle_set_rad;
  float pitch_angle_set_rad;
  float yaw_position_error_rad;
  float pitch_position_error_rad;
  float yaw_rate_feedforward_rad_s;
  float pitch_rate_feedforward_rad_s;
  float yaw_rate_request_rad_s;
  float pitch_velocity_request_rad_s;
  float yaw_rate_error_rad_s;
  float pitch_rate_error_rad_s;
  float yaw_current_request_normalized;
  float pitch_torque_request_normalized;
  v3_pid_terms_t yaw_pid;
  v3_pid_terms_t pitch_pid;
  gimbal_v3_telemetry_t telemetry;
} v3_aim_control_output_t;

v3_aim_control_config_t v3_aim_control_default_config(void);
void v3_aim_control_init(v3_aim_control_t *controller);

/*
 * Same-owner-context telemetry boundary: returns the largest valid measured
 * loop period since the previous take, then starts a new 20 Hz window.
 */
uint16_t v3_aim_control_take_dt_max_us(
  v3_aim_control_t *controller);

v3_reference_input_t v3_reference_input_from_mailbox(
  const v3_command_snapshot_t *snapshot, bool available);

v3_aim_control_output_t v3_aim_control_step(
  v3_aim_control_t *controller,
  const v3_reference_input_t *reference,
  const v3_aim_world_snapshot_t *attitude,
  const v3_aim_control_limits_t *limits,
  uint32_t now_us,
  float dt_s,
  const v3_aim_control_config_t *config);

/*
 * Named motor-integration boundaries. The controller itself remains in SI
 * axis units and normalized actuator effort; hardware ratios and capacities
 * are supplied explicitly by the Gimbal integration layer.
 */
float v3_yaw_axis_rate_to_motor_rpm(
  float axis_rate_rad_s, float motor_to_axis_ratio);
float v3_yaw_normalized_to_motor_current(
  float normalized_current, float maximum_motor_current);
float v3_pitch_axis_rate_to_dm_velocity(
  float axis_rate_rad_s, float motor_to_axis_ratio);
float v3_pitch_normalized_to_dm_torque(
  float normalized_torque, float maximum_motor_torque);

#ifdef __cplusplus
}
#endif

#endif
