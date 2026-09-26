#include "V3AimWorld.h"

#include <math.h>
#include <stddef.h>

/*
 * Bench calibration point: q_sensor_from_gimbal in [w, x, y, z] order.
 * The first V3 hardware bring-up uses the onboard INS with identity mounting.
 */
const float V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL[4] = {
  1.0f, 0.0f, 0.0f, 0.0f};

/*
 * ZYX Euler rates are ill-conditioned as |cos(pitch)| approaches zero.
 * Reject amplification above 20x (within about 2.9 degrees of vertical)
 * instead of publishing a numerically finite but physically unusable rate.
 */
#define V3_AIM_WORLD_MIN_COS_PITCH 0.05f

static bool quaternion_normalize(
  v3_quaternion_t input, v3_quaternion_t *output)
{
  float norm;
  float inverse_norm;

  if (output == NULL ||
      !isfinite(input.w) || !isfinite(input.x) ||
      !isfinite(input.y) || !isfinite(input.z)) {
    return false;
  }

  norm = sqrtf(
    input.w * input.w + input.x * input.x +
    input.y * input.y + input.z * input.z);
  if (!isfinite(norm) || norm < 0.9f || norm > 1.1f) {
    return false;
  }

  inverse_norm = 1.0f / norm;
  output->w = input.w * inverse_norm;
  output->x = input.x * inverse_norm;
  output->y = input.y * inverse_norm;
  output->z = input.z * inverse_norm;
  return true;
}

static bool vector_is_finite(v3_vector3_t vector)
{
  return isfinite(vector.x) && isfinite(vector.y) && isfinite(vector.z);
}

static v3_quaternion_t quaternion_multiply(
  v3_quaternion_t lhs, v3_quaternion_t rhs)
{
  v3_quaternion_t result;
  result.w =
    lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z;
  result.x =
    lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y;
  result.y =
    lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x;
  result.z =
    lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w;
  return result;
}

static v3_quaternion_t quaternion_inverse_unit(v3_quaternion_t quaternion)
{
  v3_quaternion_t inverse = {
    quaternion.w, -quaternion.x, -quaternion.y, -quaternion.z};
  return inverse;
}

static v3_vector3_t cross(v3_vector3_t lhs, v3_vector3_t rhs)
{
  v3_vector3_t result = {
    lhs.y * rhs.z - lhs.z * rhs.y,
    lhs.z * rhs.x - lhs.x * rhs.z,
    lhs.x * rhs.y - lhs.y * rhs.x};
  return result;
}

static v3_vector3_t quaternion_rotate(
  v3_quaternion_t quaternion, v3_vector3_t vector)
{
  const v3_vector3_t quaternion_vector = {
    quaternion.x, quaternion.y, quaternion.z};
  v3_vector3_t twice_cross = cross(quaternion_vector, vector);
  v3_vector3_t second_cross;
  v3_vector3_t result;

  twice_cross.x *= 2.0f;
  twice_cross.y *= 2.0f;
  twice_cross.z *= 2.0f;
  second_cross = cross(quaternion_vector, twice_cross);
  result.x = vector.x + quaternion.w * twice_cross.x + second_cross.x;
  result.y = vector.y + quaternion.w * twice_cross.y + second_cross.y;
  result.z = vector.z + quaternion.w * twice_cross.z + second_cross.z;
  return result;
}

static bool timestamp_is_fresh(uint32_t candidate, uint32_t previous)
{
  const uint32_t delta = candidate - previous;
  return delta != 0u && delta < UINT32_C(0x80000000);
}

static void mark_invalid(v3_aim_world_t *world, bool stale_sample)
{
  world->snapshot.valid = false;
  world->snapshot.stale_sample = stale_sample;
}

static bool compose_earth_from_gimbal(
  const v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor,
  v3_quaternion_t *q_earth_from_gimbal)
{
  v3_quaternion_t normalized_sensor;
  v3_quaternion_t composed;

  if (!quaternion_normalize(q_earth_from_sensor, &normalized_sensor)) {
    return false;
  }

  composed = quaternion_multiply(
    normalized_sensor, world->q_sensor_from_gimbal);
  return quaternion_normalize(composed, q_earth_from_gimbal);
}

static bool publish_attitude(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_gimbal,
  v3_vector3_t gyro_sensor_rad_s,
  uint32_t sample_time_us)
{
  v3_quaternion_t q_aim_world_from_gimbal;
  v3_vector3_t gyro_gimbal_rad_s;
  float forward_x;
  float forward_y;
  float forward_z;
  float horizontal;
  float roll_rad;
  float sin_roll;
  float cos_roll;

  q_aim_world_from_gimbal = quaternion_multiply(
    quaternion_inverse_unit(world->q_earth_from_aim_world),
    q_earth_from_gimbal);
  if (!quaternion_normalize(
        q_aim_world_from_gimbal, &q_aim_world_from_gimbal)) {
    return false;
  }

  gyro_gimbal_rad_s = quaternion_rotate(
    quaternion_inverse_unit(world->q_sensor_from_gimbal),
    gyro_sensor_rad_s);
  if (!vector_is_finite(gyro_gimbal_rad_s)) {
    return false;
  }

  forward_x = 1.0f - 2.0f * (
    q_aim_world_from_gimbal.y * q_aim_world_from_gimbal.y +
    q_aim_world_from_gimbal.z * q_aim_world_from_gimbal.z);
  forward_y = 2.0f * (
    q_aim_world_from_gimbal.x * q_aim_world_from_gimbal.y +
    q_aim_world_from_gimbal.w * q_aim_world_from_gimbal.z);
  forward_z = 2.0f * (
    q_aim_world_from_gimbal.x * q_aim_world_from_gimbal.z -
    q_aim_world_from_gimbal.w * q_aim_world_from_gimbal.y);
  horizontal = sqrtf(forward_x * forward_x + forward_y * forward_y);
  if (!isfinite(horizontal) ||
      horizontal < V3_AIM_WORLD_MIN_COS_PITCH) {
    return false;
  }

  roll_rad = atan2f(
    2.0f * (
      q_aim_world_from_gimbal.w * q_aim_world_from_gimbal.x +
      q_aim_world_from_gimbal.y * q_aim_world_from_gimbal.z),
    1.0f - 2.0f * (
      q_aim_world_from_gimbal.x * q_aim_world_from_gimbal.x +
      q_aim_world_from_gimbal.y * q_aim_world_from_gimbal.y));
  sin_roll = sinf(roll_rad);
  cos_roll = cosf(roll_rad);

  world->snapshot.q_aim_world_from_gimbal = q_aim_world_from_gimbal;
  world->snapshot.yaw_rad = atan2f(forward_y, forward_x);
  world->snapshot.pitch_down_rad = atan2f(-forward_z, horizontal);
  world->snapshot.yaw_rate_rad_s =
    (sin_roll * gyro_gimbal_rad_s.y +
     cos_roll * gyro_gimbal_rad_s.z) / horizontal;
  world->snapshot.pitch_rate_rad_s =
    cos_roll * gyro_gimbal_rad_s.y -
    sin_roll * gyro_gimbal_rad_s.z;
  world->snapshot.sample_time_us = sample_time_us;
  world->snapshot.valid =
    isfinite(world->snapshot.yaw_rad) &&
    isfinite(world->snapshot.pitch_down_rad) &&
    isfinite(world->snapshot.yaw_rate_rad_s) &&
    isfinite(world->snapshot.pitch_rate_rad_s);
  world->snapshot.stale_sample = false;
  return world->snapshot.valid;
}

v3_quaternion_t v3_aim_world_default_mounting(void)
{
  v3_quaternion_t mounting = {
    V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL[0],
    V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL[1],
    V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL[2],
    V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL[3]};
  return mounting;
}

static bool set_heading_origin(v3_aim_world_t *world, v3_quaternion_t q)
{
  const float x = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
  const float y = 2.0f * (q.x * q.y + q.w * q.z);
  float half_heading;
  if (hypotf(x, y) < V3_AIM_WORLD_MIN_COS_PITCH) {
    return false;
  }
  half_heading = 0.5f * atan2f(y, x);
  world->q_earth_from_aim_world =
    (v3_quaternion_t){cosf(half_heading), 0.0f, 0.0f, sinf(half_heading)};
  return true;
}

bool v3_aim_world_init(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor_at_zero,
  v3_quaternion_t q_sensor_from_gimbal,
  uint16_t pose_epoch)
{
  const v3_aim_world_t empty = {0};
  v3_quaternion_t q_earth_from_gimbal;

  if (world == NULL) {
    return false;
  }
  *world = empty;
  world->snapshot.pose_epoch = pose_epoch;

  if (!quaternion_normalize(
        q_sensor_from_gimbal, &world->q_sensor_from_gimbal) ||
      !compose_earth_from_gimbal(
        world,
        q_earth_from_sensor_at_zero,
        &q_earth_from_gimbal) ||
      !set_heading_origin(world, q_earth_from_gimbal)) {
    return false;
  }

  world->initialized = true;
  return true;
}

bool v3_aim_world_update(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor,
  v3_vector3_t gyro_sensor_rad_s,
  uint32_t sample_time_us)
{
  v3_quaternion_t q_earth_from_gimbal;

  if (world == NULL || !world->initialized) {
    return false;
  }
  if (world->has_sample &&
      !timestamp_is_fresh(sample_time_us, world->snapshot.sample_time_us)) {
    mark_invalid(world, true);
    return false;
  }
  if (!vector_is_finite(gyro_sensor_rad_s) ||
      !compose_earth_from_gimbal(
        world, q_earth_from_sensor, &q_earth_from_gimbal) ||
      !publish_attitude(
        world,
        q_earth_from_gimbal,
        gyro_sensor_rad_s,
        sample_time_us)) {
    mark_invalid(world, false);
    return false;
  }

  world->has_sample = true;
  return true;
}

bool v3_aim_world_rezero(
  v3_aim_world_t *world,
  v3_quaternion_t q_earth_from_sensor,
  uint32_t sample_time_us)
{
  const v3_vector3_t zero_gyro = {0.0f, 0.0f, 0.0f};
  v3_quaternion_t q_earth_from_gimbal;
  v3_aim_world_t candidate;

  if (world == NULL || !world->initialized) {
    return false;
  }
  if (world->has_sample &&
      !timestamp_is_fresh(sample_time_us, world->snapshot.sample_time_us)) {
    mark_invalid(world, true);
    return false;
  }
  if (!compose_earth_from_gimbal(
        world, q_earth_from_sensor, &q_earth_from_gimbal)) {
    mark_invalid(world, false);
    return false;
  }

  candidate = *world;
  if (!set_heading_origin(&candidate, q_earth_from_gimbal)) {
    mark_invalid(world, false);
    return false;
  }
  candidate.snapshot.pose_epoch++;
  if (!publish_attitude(
        &candidate, q_earth_from_gimbal, zero_gyro, sample_time_us)) {
    mark_invalid(world, false);
    return false;
  }

  candidate.has_sample = true;
  *world = candidate;
  return true;
}

v3_aim_world_snapshot_t v3_aim_world_snapshot(
  const v3_aim_world_t *world)
{
  const v3_aim_world_snapshot_t empty = {0};
  return world != NULL ? world->snapshot : empty;
}
