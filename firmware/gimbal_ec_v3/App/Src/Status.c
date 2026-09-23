#include "Status.h"
#include "Gimbal.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_miniPC_aim_t data_miniPC_aim;
extern data_miniPC_nav_t data_miniPC_nav;

static v3_gimbal_status_snapshot_t v3_status_snapshot;

void v3_gimbal_status_store(
    const v3_gimbal_status_snapshot_t *snapshot)
{
    if (snapshot == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    v3_status_snapshot = *snapshot;
    v3_status_snapshot.valid = true;
    taskEXIT_CRITICAL();
}

bool v3_gimbal_status_snapshot(
    v3_gimbal_status_snapshot_t *snapshot)
{
    bool available;

    if (snapshot == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    available = v3_status_snapshot.valid;
    if (available)
    {
        *snapshot = v3_status_snapshot;
    }
    taskEXIT_CRITICAL();
    return available;
}

void Status_Task()
{
    while(1)
    {   
        osDelay(1);
    }
    
}