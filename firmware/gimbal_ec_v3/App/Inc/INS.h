#ifndef INS_H
#define INS_H
#include "main.h"
#include "BMI088.h"
#include "dm_imu.h"
#include "IST8310.h"
#include "stdbool.h"
#include "MahonyAHRS.h"
#include "V3AimWorld.h"

/**
  * @brief                  C板获取的原始数据信息
  * @param  key             按键状态
  * @param  ist8310_a       IST8310原始数据1
  * @param  ist8310_b       IST8310原始数据2
  * @param  ist8310_c       IST8310原始数据3
  * @param  temp_ist8310    IST8310温度
  * @param  accel_x         加速度X （imu原始数据）
  * @param  accel_y         加速度Y（imu原始数据）
  * @param  accel_z         加速度Z（imu原始数据）
  * @param  gyro_p          角速度Pitch（imu原始数据）
  * @param  gyro_y          角速度Yaw（imu原始数据）
  * @param  gyro_r          角速度Row（imu原始数据）
  * @param  temp_imu        IMU温度
  * @param  pitch           Pitch角度（四元数解算后）
  * @param  yaw             Yaw角度（四元数解算后）
  * @param  roll            Roll角度（四元数解算后）
  */
 typedef struct
 {
     bool key;
     float ist8310_a;
     float ist8310_b;
     float ist8310_c;
     float temp_ist8310;
     float accel_x;
     float accel_y;
     float accel_z;
     float data_time;
     float gyro_p;
     float gyro_y;
     float gyro_r;
     float temp_imu;
     float pitch;
     float yaw;
     float roll;
 }data_ins_t;

typedef struct BMI088_REAL_DATA
{
    uint8_t status;
    float accel[3];
    float temp;
    float gyro[3];
    float time;
} bmi088_real_data_t;
typedef struct ist8310_real_data_t
{
  uint8_t status;
  float mag[3];
} ist8310_real_data_t;

void INS_Task(void const * argument);
static void imu_cmd_spi_dma(void);
static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
void gyro_offset_calc(float gyro_offset[3], float gyro[3], uint16_t *offset_time_count);
void INS_cali_gyro(float cali_scale[3], float cali_offset[3], uint16_t *time_count);
void INS_set_cali_gyro(float cali_scale[3], float cali_offset[3]);
const float *get_INS_quat_point(void);
const float *get_INS_angle_point(void);
const float *get_INS_gryo_point(void);
const float *get_INS_accel_point(void);
const float *get_INS_mag_point(void);
/* Task-context only; do not call from an ISR. */
bool INS_GetV3SensorSnapshot(v3_sensor_snapshot_t *out);

#endif