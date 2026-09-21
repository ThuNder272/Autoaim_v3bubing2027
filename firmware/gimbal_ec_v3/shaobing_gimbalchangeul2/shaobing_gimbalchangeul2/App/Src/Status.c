#include "Status.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_miniPC_aim_t data_miniPC_aim;
extern data_miniPC_nav_t data_miniPC_nav;

void Status_Task()
{
    while(1)
    {   
        osDelay(1);
    }
    
}