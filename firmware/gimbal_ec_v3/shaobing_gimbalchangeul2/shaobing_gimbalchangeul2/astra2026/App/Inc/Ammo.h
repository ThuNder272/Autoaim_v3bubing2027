#ifndef AMMO_H
#define AMMO_H

#include "main.h"
#include "remote_control.h"
#include "motor.h"
#include "INS.h"
#include "c2c.h"
#include "referee.h"
#include "UART_miniPC.h"

typedef enum
{
    STEP_AMMO_CLOSE = 100,
    STEP_AMMO_STOP = 1,
    STEP_AMMO_READY = 2,
    STEP_AMMO_FIRE = 3,
}ammo_step_e;


#define PID_trigger_vel_Kp       1
#define PID_trigger_vel_Ki       0
#define PID_trigger_vel_Kd       0       
#define PID_trigger_vel_I_MAX    1000
#define PID_trigger_vel_MAX_OUT  9000

#define PID_fire1_vel_Kp       1
#define PID_fire1_vel_Ki       0
#define PID_fire1_vel_Kd       0       
#define PID_fire1_vel_I_MAX    1000
#define PID_fire1_vel_MAX_OUT  8500

#define PID_fire2_vel_Kp       1
#define PID_fire2_vel_Ki       0
#define PID_fire2_vel_Kd       0       
#define PID_fire2_vel_I_MAX    1000
#define PID_fire2_vel_MAX_OUT  8500

#endif