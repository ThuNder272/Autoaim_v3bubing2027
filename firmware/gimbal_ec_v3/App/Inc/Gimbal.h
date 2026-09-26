
#ifndef GIMBAL_H
#define GIMBAL_H
#include "main.h"
#include "remote_control.h"
#include "motor.h"
#include "INS.h"
#include "c2c.h"
#include "referee.h"
#include "UART_miniPC.h"
#include "dm_imu.h"
#include "stdio.h"
#include "string.h"
#include "stdarg.h"
#include "V3AimControl.h"
#include "gimbal_v3_wire.h"

#define PITCH_POS_MAX 36
#define PITCH_POS_MIN 4
#define YAW_POS_MAX 7950
#define YAW_POS_MIN 5950

#define PITCH_POS_SCAN_MAX 32
#define PITCH_POS_SCAN_MIN 9
#define YAW_POS_SCAN_MAX 7800
#define YAW_POS_SCAN_MIN 6050

#define V3_GIMBAL_YAW_MOTOR_TO_AXIS_RATIO 1.0f
#define V3_GIMBAL_PITCH_MOTOR_TO_AXIS_RATIO 1.0f
#define V3_GIMBAL_YAW_MAX_CURRENT 30000.0f
#define V3_GIMBAL_PITCH_MAX_TORQUE 10.0f

typedef struct
{
   gimbal_v3_state_t state;
   gimbal_v3_telemetry_t telemetry;
   uint32_t state_sample_time_us;
   bool valid;
} v3_gimbal_status_snapshot_t;

void v3_gimbal_status_store(
   const v3_gimbal_status_snapshot_t *snapshot);
bool v3_gimbal_status_snapshot(
   v3_gimbal_status_snapshot_t *snapshot);

/* Local task-context service request only; no UART command is assigned.
 * Coalesces pending requests. Gimbal consumes it once with a fresh INS sample. */
bool Gimbal_V3_RequestRezero(void);

#define Q 0.1f
#define R 0.5f

typedef enum 
{
   STEP_GIMBAL_STOP  = 0,
   STEP_GIMBAL_TRANS = 1,//复位
   STEP_GIMBAL_START = 2,//启动
   STEP_GIMBAL_AUTO_SCAN_MOVE  = 30,//扫描
   STEP_GIMBAL_AUTO_SCAN_ROTATE = 31,
   STEP_GIMBAL_AUTO_LOCK = 4,//锁定
   STEP_GIMBAL_FIRST = 100,
   STEP_GIMBAL_CLOSE = 101,
}gimbal_step_e;

/* The PID_* macros below serve the legacy gimbal path. V3 inertial-angle
 * gains are in v3_aim_control_default_config() (V3AimControl.c); its current
 * values are software defaults, not measured Task 17 hardware tuning. */
#define PID_yaw_pos_vel_Kp     75//125//120
#define PID_yaw_pos_vel_Ki     2//3.4//2.5
#define PID_yaw_pos_vel_Kd     10//0  
#define PID_yaw_pos_vel_imax   30000
#define PID_yaw_pos_vel_maxout 30000

#define PID_yaw_pos_Kp     0.73//2.1//2//0.1
#define PID_yaw_pos_Ki     0.001//0.00022//0.00022
#define PID_yaw_pos_Kd     0.1//2.5//4  
#define PID_yaw_pos_imax   200
#define PID_yaw_pos_maxout 600

#define PID_pitch_pos_Kp     0.21//2.1//2//0.1
#define PID_pitch_pos_Ki     0//0.0004//0.00022//0.00022
#define PID_pitch_pos_Kd     0.35//2.5//4  
#define PID_pitch_pos_imax   200
#define PID_pitch_pos_maxout 600

#define PID_yaw_pos_lock_vel_Kp     162//190//140//120//140//125//120
#define PID_yaw_pos_lock_vel_Ki     0.001//0.085//2//3.4//2.5
#define PID_yaw_pos_lock_vel_Kd     10//10//0  
#define PID_yaw_pos_lock_vel_imax   30000
#define PID_yaw_pos_lock_vel_maxout 30000

#define PID_yaw_pos_lock_Kp     2.7//1.6//2.1//1.2//1.4//0.16//5//4.7//5//4.7//2.1//2//0.1
#define PID_yaw_pos_lock_Ki     0//0.004//0.0002//0.002//0.00022//0.00022
#define PID_yaw_pos_lock_Kd     0.7//0.1//2.5//4  
#define PID_yaw_pos_lock_imax   100
#define PID_yaw_pos_lock_maxout 300

#define PID_yaw_scan_vel_Kp     80//120//90//100
#define PID_yaw_scan_vel_Ki     20//40//20
#define PID_yaw_scan_vel_Kd     0  
#define PID_yaw_scan_vel_imax   30000
#define PID_yaw_scan_vel_maxout 30000

#define PID_pitch_lock_pos_Kp     2.2//2.1//2//0.1
#define PID_pitch_lock_pos_Ki     0.001//0.0002//0.001//0.0004//0.00022//0.00022
#define PID_pitch_lock_pos_Kd     1.2//2.5//4  
#define PID_pitch_lock_pos_imax   200
#define PID_pitch_lock_pos_maxout 600

float Kalman_Angle(float angle, float KQ, float KR);

#endif
