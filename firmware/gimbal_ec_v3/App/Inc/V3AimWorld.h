#ifndef V3_AIM_WORLD_H
#define V3_AIM_WORLD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float w;
  float x;
  float y;
  float z;
} v3_quaternion_t;

typedef struct {
  float x;
  float y;
  float z;
} v3_vector3_t;

typedef struct {
  v3_quaternion_t q_earth_from_sensor;
  v3_vector3_t gyro_sensor_rad_s;
  uint32_t sample_time_us;
} v3_sensor_snapshot_t;

typedef struct {
  v3_quaternion_t q_aim_world_from_gimbal;
  float yaw_rad;
  float pitch_down_rad;
  float yaw_rate_rad_s;
  float pitch_rate_rad_s;
  uint32_t sample_time_us;
  uint16_t pose_epoch;
  bool valid;
  bool stale_sample;
} v3_aim_world_snapshot_t;

typedef struct {
  v3_quaternion_t q_sensor_from_gimbal;
  /* Heading only: earth and aim_world share the gravity-aligned vertical. */
  v3_quaternion_t q_earth_from_aim_world;
  v3_aim_world_snapshot_t snapshot;
  bool initialized;
  bool has_sample;
} v3_aim_world_t;

/*
 * Bench-calibratable [w, x, y, z] mounting rotation. It maps vectors from the
 * gun/gimbal frame into the onboard INS sensor frame.
 */
extern const float V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL[4];

v3_quaternion_t v3_aim_world_default_mounting(void);

bool v3_aim_world_init(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor_at_zero,
  v3_quaternion_t q_sensor_from_gimbal,
  uint16_t pose_epoch);

bool v3_aim_world_update(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor,
  v3_vector3_t gyro_sensor_rad_s,
  uint32_t sample_time_us);

bool v3_aim_world_rezero(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor,
  uint32_t sample_time_us);

v3_aim_world_snapshot_t v3_aim_world_snapshot(
  const v3_aim_world_t *world);

#ifdef __cplusplus
}
#endif

#endif
