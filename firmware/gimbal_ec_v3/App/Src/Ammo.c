#include "Ammo.h"
#include "chain_debug.h"

ammo_step_e ammo_step = STEP_AMMO_CLOSE;

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_miniPC_aim_t data_miniPC_aim;
extern data_miniPC_nav_t data_miniPC_nav;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

static int shoot_G_time = 0;

pid_type_def PID_ammo_vel[4] = {0};

int ammo_current[2];

void Ammo_Task()
{
    PID_init(&PID_ammo_vel[0] , PID_trigger_vel_Kp , PID_trigger_vel_Ki , PID_trigger_vel_Kd , PID_trigger_vel_I_MAX , PID_trigger_vel_MAX_OUT);
    PID_init(&PID_ammo_vel[1] , PID_fire1_vel_Kp , PID_fire1_vel_Ki , PID_fire1_vel_Kd , PID_fire1_vel_I_MAX , PID_fire1_vel_MAX_OUT);
    PID_init(&PID_ammo_vel[2] , PID_fire2_vel_Kp , PID_fire2_vel_Ki , PID_fire2_vel_Kd , PID_fire2_vel_I_MAX , PID_fire2_vel_MAX_OUT);
    while(1)
    {
        chain_debug_mark_ammo_loop();
        //DJ_124_ctrl_vel(&hcan1, AMMO_ALL_ID, PID_ammo_vel, data_motor.Ammo_motor_measure, 3600, 0, 0, 0);
        //if(data_motor.Ammo_motor_measure[0].given_current >= 9000)
        //{ 
        //    shoot_G_time = 7;
        //}
        //if(shoot_G_time != 0)
        //{
        //    shoot_G_time -= 1;
        //    DJ_124_ctrl_vel(&hcan1 , AMMO_ALL_ID , PID_ammo_vel , data_motor.Ammo_motor_measure ,-6000 , -4900, 4900 , 0);
        //}
        //else
        //{
        //    DJ_124_ctrl_vel(&hcan1 , AMMO_ALL_ID , PID_ammo_vel , data_motor.Ammo_motor_measure , 4200 , -4900, 4900 , 0);
        //}

        switch(ammo_step)
        {
            case STEP_AMMO_CLOSE:
            {
                if(data_c2g_gimbal.c2c_info_ammo_power == 0)
                {
                    ammo_step = STEP_AMMO_CLOSE;
                }
                else if(data_c2g_gimbal.c2c_info_ammo_power == 1)
                {
                    ammo_step = STEP_AMMO_STOP;
                }

                break;
            }

            case STEP_AMMO_STOP:
            {
                DJ_124_ctrl(&hcan1, AMMO_ALL_ID, 0, 0, 0, 0);

                if(data_c2g_gimbal.c2c_info_ammo_power == 0)
                {
                    ammo_step = STEP_AMMO_CLOSE;
                }
                else if(data_c2g_gimbal.c2c_info_ammo_power == 1)
                {
                    if(data_rc.status_ammo == 0)
                    {
                        ammo_step = STEP_AMMO_STOP;
                    }
                    else if(data_rc.status_ammo == 1|| data_rc.status_ammo == 2)
                    {
                        ammo_step = STEP_AMMO_READY;
                    }
                }

                break;
            }

            case STEP_AMMO_READY:
            {
                //ammo_current[0] = PID_Calc(&PID_ammo_vel[1], data_motor.Ammo_motor_measure[1].speed_rpm, -5200);
                //ammo_current[1] = PID_Calc(&PID_ammo_vel[2], data_motor.Ammo_motor_measure[2].speed_rpm, 5200);
                DJ_124_ctrl_vel(&hcan1 , 0x1FF , PID_ammo_vel , data_motor.Ammo_motor_measure , 0 , -6300 , 6300 , 0);
                //DJ_124_ctrl(&hcan1, 0x1FF, 0, ammo_current[0], ammo_current[1], 0);

                if(data_c2g_gimbal.c2c_info_ammo_power == 0)
                {
                    ammo_step = STEP_AMMO_CLOSE;
                }
                else if(data_c2g_gimbal.c2c_info_ammo_power == 1)
                {
                    if(data_rc.status_ammo == 0)
                    {
                        ammo_step = STEP_AMMO_STOP;
                    }
                    else if(data_rc.status_ammo == 1 && data_miniPC_aim.fire_ready == 0)// && data_miniPC_nav.aim_mode == 0)
                    {
                      ammo_step = STEP_AMMO_READY;
                    }
                    else if(data_rc.status_ammo == 1 && data_miniPC_aim.fire_ready ==  1)// && data_miniPC_nav.aim_mode == 1)// && data_miniPC_nav.aim_mode == 1)
                    {
                        ammo_step = STEP_AMMO_FIRE;
                    }
                }
                
                break;
            }

            case STEP_AMMO_FIRE:
            {
                //DJ_124_ctrl_vel(&hcan1, AMMO_ALL_ID, PID_ammo_vel, data_motor.Ammo_motor_measure, 3600, -5400, 5400, 0);
                if(data_c2g_gimbal.shooter_17mm_heat > 200)
                {
                    DJ_124_ctrl_vel(&hcan1 , AMMO_ALL_ID , PID_ammo_vel , data_motor.Ammo_motor_measure , 0 , -5400 , 5400 , 0);
                }
                else
                {
                    if(data_motor.Ammo_motor_measure[0].given_current >= 7000)
                    {
                        shoot_G_time = 5;
                    }
                    if(shoot_G_time != 0)
                    {
                        shoot_G_time -= 1;
                        DJ_124_ctrl_vel(&hcan1 , AMMO_ALL_ID , PID_ammo_vel , data_motor.Ammo_motor_measure , -6700 , -6300 , 6300 , 0);
                    }
                    else
                    {
                        DJ_124_ctrl_vel(&hcan1 , AMMO_ALL_ID , PID_ammo_vel , data_motor.Ammo_motor_measure , 5000 , -6300 , 6300 , 0);
                    }
                }

                if(data_c2g_gimbal.c2c_info_ammo_power == 0)
                {
                    ammo_step = STEP_AMMO_CLOSE;
                }
                else if(data_c2g_gimbal.c2c_info_ammo_power == 1)
                {
                    if(data_rc.status_ammo == 0)
                    {
                        ammo_step = STEP_AMMO_STOP;
                    }
                    else if(data_rc.status_ammo == 1 && data_miniPC_aim.fire_ready == 0)
                    {
                      ammo_step = STEP_AMMO_READY;
                    }
                    else if(data_rc.status_ammo == 1 && data_miniPC_aim.fire_ready == 1)// && data_miniPC_nav.aim_mode == 1)
                    {
                        ammo_step = STEP_AMMO_FIRE;
                    }
                }

                break;
            }
        }
        osDelay(5);
    }
}
