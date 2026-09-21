#include "Gimbal.h"
#include "chain_debug.h"

gimbal_step_e gimbal_step = STEP_GIMBAL_CLOSE;

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
//extern data_g2c_gimbal_t data_g2c_gimbal;
//extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern  data_miniPC_nav_t data_miniPC_nav;
extern  data_miniPC_aim_t data_miniPC_aim;
extern imu_t imu1, imu2;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

pid_type_def PID_yaw_pos_vel[4] = {0};
pid_type_def PID_yaw_pos[4] = {0};
pid_type_def PID_pitch_pos[4] = {0};
pid_type_def PID_yaw_pos_lock_vel[4] = {0};
pid_type_def PID_yaw_pos_lock[4] = {0};
pid_type_def PID_yaw_scan_vel[4] = {0};
pid_type_def PID_Pitch_vel;
pid_type_def PID_pitch_lock_pos[4] = {0};

float pitch_total;
float yaw_total;

float pitch_auto_scan_pos;
float pitch_motor_pos = 0;
float pitch_pos_zero = 20;

float yaw_auto_scan_pos;
float yaw_motor_pos = 0;
float yaw_auto_scan_vel = 7;//12;
float yaw_auto_scan_vel_set = 7;//12;

float pitch_auto_scan_pos;
float pitch_auto_scan_vel = 2.4;//7;
float pitch_auto_scan_vel_set = 2.4;//7;

float pitch_auto_lock_pos = 0;
float yaw_auto_lock_pos = 0;

float pitch_lock_vel = 0.0;

int yaw_pos_zero = 6873;
int count = 0;

float pitch_start_vel = 0.0;

float yaw_aim_speed;

float P = 1.0;
float angle_pre = 0.0f;  // 卡尔曼滤波状态记忆

void Gimbal_Task()
{
    //DM_motor_enable(&hcan1 , CAN_PIT_MOTOR_T_ID);
    //DM_motor_enable(&hcan1 , CAN_YAW_MOTOR_T_ID + 0x200);
    DM_motor_enable(&hcan1 , CAN_PIT_MOTOR_T_ID + 0x200);
    PID_init(&PID_yaw_pos_vel[0] , PID_yaw_pos_vel_Kp , PID_yaw_pos_vel_Ki , PID_yaw_pos_vel_Kd , PID_yaw_pos_vel_imax , PID_yaw_pos_vel_maxout);
    PID_init(&PID_yaw_pos[0] , PID_yaw_pos_Kp, PID_yaw_pos_Ki , PID_yaw_pos_Kd , PID_yaw_pos_imax , PID_yaw_pos_maxout);
    PID_init(&PID_pitch_pos[0] , PID_pitch_pos_Kp, PID_pitch_pos_Ki , PID_pitch_pos_Kd , PID_pitch_pos_imax , PID_pitch_pos_maxout);
    PID_init(&PID_yaw_pos_lock_vel[0] , PID_yaw_pos_lock_vel_Kp , PID_yaw_pos_lock_vel_Ki , PID_yaw_pos_lock_vel_Kd , PID_yaw_pos_lock_vel_imax , PID_yaw_pos_lock_vel_maxout);
    PID_init(&PID_yaw_pos_lock[0] , PID_yaw_pos_lock_Kp, PID_yaw_pos_lock_Ki , PID_yaw_pos_lock_Kd , PID_yaw_pos_lock_imax , PID_yaw_pos_lock_maxout);
    PID_init(&PID_yaw_scan_vel[0] , PID_yaw_scan_vel_Kp, PID_yaw_scan_vel_Ki , PID_yaw_scan_vel_Kd , PID_yaw_scan_vel_imax , PID_yaw_scan_vel_maxout);
    PID_init(&PID_pitch_lock_pos[0] , PID_pitch_lock_pos_Kp, PID_pitch_lock_pos_Ki , PID_pitch_lock_pos_Kd , PID_pitch_lock_pos_imax , PID_pitch_lock_pos_maxout);
    //DM_motor_zeroset(&hcan1, CAN_PIT_MOTOR_T_ID);
    //osDelay(10);
    
    while(1)
    {
        chain_debug_mark_gimbal_loop();
        DM_motor_enable(&hcan1 , CAN_PIT_MOTOR_T_ID + 0x200);
        osDelay(10);
        //DM_motor_enable(&hcan1 , CAN_PIT_MOTOR_T_ID);

        IMU_RequestData(&hcan2, 0x02, 3);
        osDelay(2);
        IMU_RequestData(&hcan1, 0x03, 3);
         switch(gimbal_step)
        {
            case STEP_GIMBAL_CLOSE: // 断电
            {
                if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
                {
                    gimbal_step = STEP_GIMBAL_FIRST;
                }

                break;
            }
            case STEP_GIMBAL_FIRST:
            {
                if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
                {
                    //DM_motor_enable(&hcan1 , CAN_PIT_MOTOR_T_ID + 0x200);
                    //DM_motor_enable(&hcan1 , CAN_PIT_MOTOR_T_ID);
                    gimbal_step = STEP_GIMBAL_STOP;
                }

                break;
            }
            case STEP_GIMBAL_STOP:
            {
                DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, 0, 0, 0, 0, 0);
                osDelay(2);
                DJ_124_ctrl(&hcan1 , GIMBAL_yaw_ID , 0 , 0 , 0 , 0);
                if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
                {
                    if(data_rc.status_gimbal==0)
                    {
                        gimbal_step = STEP_GIMBAL_STOP;
                    }
                    else if(data_rc.status_gimbal==1 ||data_rc.status_gimbal == 2)
                    {
                        gimbal_step = STEP_GIMBAL_START;
                    }
                }

                break;
            }

            case STEP_GIMBAL_TRANS:
            {
                pitch_motor_pos = pitch_pos_zero;
                yaw_motor_pos = yaw_pos_zero;

                DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, pitch_pos_zero, 0, 19, 0.75, 0.4);
                DJ_124_ctrl_pos(&hcan1 , GIMBAL_yaw_ID , PID_yaw_pos ,PID_yaw_pos_vel , data_motor.yaw_motor_measure , yaw_pos_zero , 0 , 0 , 0);

                if(data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if(data_c2g_gimbal.c2c_info_gimbal_power == 1)
                {
                    if(data_rc.status_gimbal == 0)
                    {
                        gimbal_step = STEP_GIMBAL_STOP;
                    }
                    else if(data_rc.status_gimbal == 1)
                    {
                        if((data_motor.Pit_motor_measure.pos - pitch_pos_zero) < 2 && (data_motor.yaw_motor_measure[0].ecd - yaw_pos_zero) < 20)
                        {
                            //pitch_pos_zero = data_motor.Pit_motor_measure.pos;
                            //yaw_motor_pos = data_motor.yaw_motor_measure[0].ecd;
                            gimbal_step = STEP_GIMBAL_START;
                        }
                        else
                        {
                            gimbal_step = STEP_GIMBAL_TRANS;
                        }
                    }
                    else if(data_rc.status_gimbal == 2)
                    {
                        if(data_miniPC_nav.mode == 0)
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_SCAN_MOVE; //正常扫
                            // gimbal_step = STEP_GIMBAL_AUTO_SCAN_ROTATE; //全是1
                        }
                        else if ((data_miniPC_nav.mode == 1))
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_SCAN_ROTATE;
                        }
                    }
                }
            }

//            case STEP_GIMBAL_TRANS:
//            {
//                DJ_124_ctrl_pos(&hcan1, GIMBAL_yaw_ID, PID_yaw_pos, PID_yaw_pos_vel, data_motor.yaw_motor_measure, 1400, 0, 0, 0);
//
//                if(data_c2g_gimbal.c2c_info_gimbal_power == 0)
//                {
//                    gimbal_step = STEP_GIMBAL_CLOSE;
//                }
//                else if(data_c2g_gimbal.c2c_info_gimbal_power == 1)
//                {
//                    if(data_rc.status_gimbal == 0)
//                    {
//                        gimbal_step = STEP_GIMBAL_STOP;
//                    }
//                    else if(data_rc.status_gimbal == 1)
//                    {
//                        gimbal_step = STEP_GIMBAL_START;
//                    }
//                    else if(data_rc.status_gimbal == 2)
//                    {
//                        gimbal_step = STEP_GIMBAL_AUTO_SCAN;
//                    }
//                }
//
//                break;
//            }
            case STEP_GIMBAL_START:
            {
                pitch_motor_pos = data_rc.angle_pitch + pitch_pos_zero;
                pitch_start_vel = PID_Calc_INS(&PID_pitch_pos[0] , imu2.roll , 0.0);

                if(pitch_motor_pos>=PITCH_POS_MAX)
                {
                    pitch_motor_pos = PITCH_POS_MAX;
                }
                if(pitch_motor_pos <= PITCH_POS_MIN)
                {
                    pitch_motor_pos = PITCH_POS_MIN;
                }
                //DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, 0, pitch_start_vel, 0, 1.65, 0.64);
                DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, pitch_pos_zero, 0, 19, 0.75, 0.4);
                osDelay(2);
                DJ_124_ctrl_pos(&hcan1 , GIMBAL_yaw_ID , PID_yaw_pos ,PID_yaw_pos_vel , data_motor.yaw_motor_measure , yaw_pos_zero  , 0 , 0 , 0);
//                usart_printf(&huart1,"%d,%d\n",(int)(pitch_motor_pos*10),(int)(data_motor.Pit_motor_measure.pos*10));
              
                if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
                {
                    if(data_rc.status_gimbal==0)
                    {
                        gimbal_step = STEP_GIMBAL_STOP;
                    }
                    else if(data_rc.status_gimbal==1)
                    {
                        gimbal_step = STEP_GIMBAL_START;
                    }
                    else if(data_rc.status_gimbal == 2)
                    {
                        if (data_miniPC_aim.aim_ready == 0)
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_SCAN_MOVE;
                        }
                        else if(data_miniPC_aim.aim_ready == 1)
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_LOCK;
                        }
                        
                    }
                }

                break;
            }

            case STEP_GIMBAL_AUTO_SCAN_MOVE:
            {
                //pitch_auto_scan_vel = pitch_auto_scan_vel_set;
                //yaw_auto_scan_vel = yaw_auto_scan_vel_set;

                pitch_auto_scan_pos = data_motor.Pit_motor_measure.pos;
                yaw_auto_scan_pos = data_motor.yaw_motor_measure[0].ecd;

                if(pitch_auto_scan_vel >= 0)
                {
                    if(data_motor.Pit_motor_measure.pos >= PITCH_POS_SCAN_MAX)
                    {
                        pitch_auto_scan_vel = -pitch_auto_scan_vel_set;
                    }
                    else
                    {
                        pitch_auto_scan_vel = pitch_auto_scan_vel_set;
                    }
                }
                else if(pitch_auto_scan_vel < 0)
                {
                    if(data_motor.Pit_motor_measure.pos <= PITCH_POS_SCAN_MIN)
                    {
                        pitch_auto_scan_vel = pitch_auto_scan_vel_set;
                    }
                    else
                    {
                        pitch_auto_scan_vel = -pitch_auto_scan_vel_set;
                    }
                }

                if(yaw_auto_scan_vel >= 0)
                {
                    if(data_motor.yaw_motor_measure[0].ecd >= YAW_POS_SCAN_MAX)
                    {
                        yaw_auto_scan_vel = -yaw_auto_scan_vel_set;
                    }
                    else
                    {
                        yaw_auto_scan_vel = yaw_auto_scan_vel_set;
                    }
                }
                else if(yaw_auto_scan_vel < 0)
                {
                    if(data_motor.yaw_motor_measure[0].ecd <= YAW_POS_SCAN_MIN)
                    {
                        yaw_auto_scan_vel = yaw_auto_scan_vel_set;
                    }
                    else
                    {
                        yaw_auto_scan_vel = -yaw_auto_scan_vel_set;
                    }
                }

                //if(data_motor.Pit_motor_measure.pos >= PITCH_POS_MAX)
                //{
                //    data_motor.Pit_motor_measure.pos = PITCH_POS_MAX;
                //}
                //else if(data_motor.Pit_motor_measure.pos <= PITCH_POS_MIN)
                //{
                //    data_motor.Pit_motor_measure.pos = PITCH_POS_MIN;
                //}
                //if(data_motor.yaw_motor_measure[0].ecd >= YAW_POS_MAX)
                //{
                //    data_motor.yaw_motor_measure[0].ecd = YAW_POS_MAX;
                //}
                //else if(data_motor.yaw_motor_measure[0].ecd <= YAW_POS_MIN)
                //{
                //    data_motor.yaw_motor_measure[0].ecd = YAW_POS_MIN;
                //}

                DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, 0, pitch_auto_scan_vel, 0, 0.6, 0);
                //DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, 0, 0, 0, 0, 0);
                //DM_motor_MIT_ctrl(&hcan1 , CAN_PIT_MOTOR_T_ID , 0 , pitch_motor_auto_vel , 0 , 0.75 , 0);
                osDelay(1);
                DJ_124_ctrl_vel(&hcan1 , GIMBAL_yaw_ID ,PID_yaw_scan_vel , data_motor.yaw_motor_measure , yaw_auto_scan_vel , 0 , 0 , 0);
                //DJ_124_ctrl_pos(&hcan1 , GIMBAL_yaw_ID , PID_yaw_pos ,PID_yaw_pos_vel , data_motor.yaw_motor_measure , yaw_pos_zero  , 0 , 0 , 0);
                //DJ_124_ctrl(&hcan1, GIMBAL_yaw_ID, 0, 0, 0, 0);

                if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
                {
                    if(data_rc.status_gimbal==0)
                    {
                        gimbal_step = STEP_GIMBAL_STOP;
                    }
                    else if(data_rc.status_gimbal==1)
                    {
                        gimbal_step = STEP_GIMBAL_START;
                    }
                    else if(data_rc.status_gimbal == 2)
                    {
                        if (data_miniPC_aim.aim_ready == 0)
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_SCAN_MOVE;
                        }
                        else if(data_miniPC_aim.aim_ready == 1)
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_LOCK;
                        }
                    }
                }

                break;
            }

            //case STEP_GIMBAL_AUTO_SCAN_ROTATE:
            //{
            //    //pitch_auto_scan_vel = pitch_auto_scan_vel_set;
            //    //yaw_auto_scan_vel = yaw_auto_scan_vel_set;
//
            //    pitch_auto_scan_pos = data_motor.Pit_motor_measure.pos;
            //    yaw_auto_scan_pos = data_motor.yaw_motor_measure[0].ecd;
//
            //    if(pitch_auto_scan_vel >= 0)
            //    {
            //        if(data_motor.Pit_motor_measure.pos >= PITCH_POS_SCAN_MAX)
            //        {
            //            pitch_auto_scan_vel = -pitch_auto_scan_vel_set;
            //        }
            //        else
            //        {
            //            pitch_auto_scan_vel = pitch_auto_scan_vel_set;
            //        }
            //    }
            //    else if(pitch_auto_scan_vel < 0)
            //    {
            //        if(data_motor.Pit_motor_measure.pos <= PITCH_POS_SCAN_MIN)
            //        {
            //            pitch_auto_scan_vel = pitch_auto_scan_vel_set;
            //        }
            //        else
            //        {
            //            pitch_auto_scan_vel = -pitch_auto_scan_vel_set;
            //        }
            //    }
//
            //    if(yaw_auto_scan_vel >= 0)
            //    {
            //        if(data_motor.yaw_motor_measure[0].ecd >= YAW_POS_SCAN_MAX)
            //        {
            //            yaw_auto_scan_vel = -yaw_auto_scan_vel_set;
            //        }
            //        else
            //        {
            //            yaw_auto_scan_vel = yaw_auto_scan_vel_set;
            //        }
            //    }
            //    else if(yaw_auto_scan_vel < 0)
            //    {
            //        if(data_motor.yaw_motor_measure[0].ecd <= YAW_POS_SCAN_MIN)
            //        {
            //            yaw_auto_scan_vel = yaw_auto_scan_vel_set;
            //        }
            //        else
            //        {
            //            yaw_auto_scan_vel = -yaw_auto_scan_vel_set;
            //        }
            //    }
//
            //    //if(data_motor.Pit_motor_measure.pos >= PITCH_POS_MAX)
            //    //{
            //    //    data_motor.Pit_motor_measure.pos = PITCH_POS_MAX;
            //    //}
            //    //else if(data_motor.Pit_motor_measure.pos <= PITCH_POS_MIN)
            //    //{
            //    //    data_motor.Pit_motor_measure.pos = PITCH_POS_MIN;
            //    //}
            //    //if(data_motor.yaw_motor_measure[0].ecd >= YAW_POS_MAX)
            //    //{
            //    //    data_motor.yaw_motor_measure[0].ecd = YAW_POS_MAX;
            //    //}
            //    //else if(data_motor.yaw_motor_measure[0].ecd <= YAW_POS_MIN)
            //    //{
            //    //    data_motor.yaw_motor_measure[0].ecd = YAW_POS_MIN;
            //    //}
//
            //    DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, 0, pitch_auto_scan_vel, 0, 0.6, 0);
            //    //DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, 0, 0, 0, 0, 0);
            //    //DM_motor_MIT_ctrl(&hcan1 , CAN_PIT_MOTOR_T_ID , 0 , pitch_motor_auto_vel , 0 , 0.75 , 0);
            //    osDelay(1);
            //    //DJ_124_ctrl_vel(&hcan1 , GIMBAL_yaw_ID ,PID_yaw_scan_vel , data_motor.yaw_motor_measure , yaw_auto_scan_vel , 0 , 0 , 0);
            //    DJ_124_ctrl_pos(&hcan1 , GIMBAL_yaw_ID , PID_yaw_pos ,PID_yaw_pos_vel , data_motor.yaw_motor_measure , yaw_pos_zero  , 0 , 0 , 0);
            //    //DJ_124_ctrl(&hcan1, GIMBAL_yaw_ID, 0, 0, 0, 0);
//
            //    if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
            //    {
            //        gimbal_step = STEP_GIMBAL_CLOSE;
            //    }
            //    else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
            //    {
            //        if(data_rc.status_gimbal==0)
            //        {
            //            gimbal_step = STEP_GIMBAL_STOP;
            //        }
            //        else if(data_rc.status_gimbal==1)
            //        {
            //            gimbal_step = STEP_GIMBAL_START;
            //        }
            //        else if(data_rc.status_gimbal == 2)
            //        {
            //            if(data_miniPC_aim.aim_ready == 0)
            //            {
            //                if(data_miniPC_nav.mode == 0)
            //                {
            //                    gimbal_step = STEP_GIMBAL_AUTO_SCAN_MOVE;
            //                }
            //                else if ((data_miniPC_nav.mode == 1))
            //                {
            //                    gimbal_step = STEP_GIMBAL_AUTO_SCAN_ROTATE;
            //                }
            //                
            //            }
            //            else if(data_miniPC_aim.aim_ready == 1)
            //            {
            //                gimbal_step = STEP_GIMBAL_AUTO_LOCK;
            //            }
            //        }
            //    }
//
            //    break;
            //}

            case STEP_GIMBAL_AUTO_LOCK:
            {
                // miniPC 下发的 aim_yaw/aim_pitch 为 0.01°（centideg）
                const float aim_pitch_deg_raw = (float)data_miniPC_aim.aim_pitch * 0.01f;
                float aim_pitch_deg = aim_pitch_deg_raw;
                if (aim_pitch_deg > -0.03f && aim_pitch_deg < 0.03f)
                {
                    aim_pitch_deg = 0.0f;
                }

                //const float aim_yaw_ecd_f = (float)data_miniPC_aim.aim_yaw * (8192.0f / 36000.0f);
                const float aim_yaw_ecd_f = (float)data_miniPC_aim.aim_yaw / 100.0f;
                int16_t aim_yaw_ecd = (aim_yaw_ecd_f >= 0.0f) ? (int16_t)(aim_yaw_ecd_f + 0.5f)
                                                              : (int16_t)(aim_yaw_ecd_f - 0.5f);

                //if (aim_yaw_ecd > -1 && aim_yaw_ecd < 1)
                //{
                //    aim_yaw_ecd = 0;
                //}

                pitch_motor_pos = data_motor.Pit_motor_measure.pos + aim_pitch_deg;
                yaw_motor_pos = data_motor.yaw_motor_measure[0].ecd + aim_yaw_ecd;

                //yaw_motor_pos =aim_yaw_ecd;

                if(pitch_motor_pos >= PITCH_POS_SCAN_MAX)
                {
                    pitch_motor_pos = PITCH_POS_SCAN_MAX;
                }
                else if(pitch_motor_pos <= PITCH_POS_SCAN_MIN)
                {
                    pitch_motor_pos = PITCH_POS_SCAN_MIN;
                }

                if(yaw_motor_pos >= YAW_POS_SCAN_MAX)
                {
                    yaw_motor_pos = YAW_POS_SCAN_MAX;
                }
                else if(yaw_motor_pos <= YAW_POS_SCAN_MIN)
                {
                    yaw_motor_pos = YAW_POS_SCAN_MIN;
                }
                
                // 不能用 PID_yaw_pos_lock[0] 算 pitch:它与下方 yaw 的 PID 共用结构体,
                // 会把 pitch 误差写进 yaw 的 last_error/dout,造成 D 项串扰(锁定时右上冲来源之一)。
                // pitch_lock_vel 无人使用,改指专用 pitch 结构避免污染 yaw 状态。
                pitch_lock_vel = PID_Calc_INS(&PID_pitch_lock_pos[0], 0, aim_pitch_deg);
                //DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, pitch_motor_pos, 5, 7.5, 0.22, 0.13);
                //DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, pitch_motor_pos, 0,16, 2.5, -0.7);
                DM_motor_MIT_ctrl(&hcan1, CAN_PIT_MOTOR_T_ID, pitch_motor_pos, 0,20, 2.2, 0.5);
                osDelay(1);

                if(data_miniPC_aim.aim_yaw > 0)
                {
                    aim_yaw_ecd = aim_yaw_ecd;
                }
                else if(data_miniPC_aim.aim_yaw < 0)
                {
                    aim_yaw_ecd = aim_yaw_ecd;
                }

                if(data_motor.yaw_motor_measure[0].ecd >= YAW_POS_MAX || data_motor.yaw_motor_measure[0].ecd <= YAW_POS_MIN)
                {
                    //DJ_124_ctrl_pos(&hcan1, GIMBAL_yaw_ID, PID_yaw_pos_lock, PID_yaw_pos_lock_vel, data_motor.yaw_motor_measure, YAW_POS_MAX, 0, 0, 0);
                    aim_yaw_ecd = 0;
                }

                aim_yaw_ecd = (int16_t)Kalman_Angle((float)aim_yaw_ecd, Q, R);
                yaw_aim_speed = PID_Calc_INS(&PID_yaw_pos_lock[0], 0, aim_yaw_ecd);

                //if(aim_yaw_ecd > 3.7)
                //{
                //    yaw_aim_speed = yaw_aim_speed + 2 * aim_yaw_ecd;
                //}

                DJ_124_ctrl_vel(&hcan1, GIMBAL_yaw_ID, PID_yaw_pos_lock_vel, data_motor.yaw_motor_measure , yaw_aim_speed , 0 , 0 , 0);
                //DJ_124_ctrl_pos(&hcan1 , GIMBAL_yaw_ID , PID_yaw_pos ,PID_yaw_pos_vel , data_motor.yaw_motor_measure , yaw_pos_zero  , 0 , 0 , 0);

                //DJ_124_ctrl_pos(&hcan1 , GIMBAL_yaw_ID , PID_yaw_pos_lock ,PID_yaw_pos_lock_vel , data_motor.yaw_motor_measure , yaw_motor_pos , 0 , 0 , 0);
                
                if (data_c2g_gimbal.c2c_info_gimbal_power == 0)
                {
                    gimbal_step = STEP_GIMBAL_CLOSE;
                }
                else if (data_c2g_gimbal.c2c_info_gimbal_power == 1) 
                {
                    if(data_rc.status_gimbal==0)
                    {
                        gimbal_step = STEP_GIMBAL_STOP;
                    }
                    else if(data_rc.status_gimbal==1)
                    {
                        gimbal_step = STEP_GIMBAL_START;
                    }
                    else if( data_rc.status_gimbal == 2)
                    {
                        if(data_miniPC_aim.aim_ready == 0)
                        {
                            count++;

                            if(count > 40)
                            {
                                gimbal_step = STEP_GIMBAL_AUTO_SCAN_MOVE;

                                count = 0;
                            }
                            else
                            {
                                gimbal_step = STEP_GIMBAL_AUTO_LOCK;
                            }
                        }
                        else if(data_miniPC_aim.aim_ready == 1)
                        {
                            gimbal_step = STEP_GIMBAL_AUTO_LOCK;
                        }
                    }
                }
            }
  
        }
        osDelay(4);
    }
}

//float P = 1.0;

float Kalman_Angle(float angle, float KQ, float KR)
{
    float P_Pre = P + KQ;           // 预测误差协方差
    float K = P_Pre / (P_Pre + KR); // 卡尔曼增益
    
    angle_pre = angle_pre + K * (angle - angle_pre);  // 最优估计更新
    P = (1.0f - K) * P_Pre;         // 更新误差协方差
    
    return angle_pre;
}

float last_in = 0.0;
float T = 0.001;

float ForwardFeed(float in)
{
    float out = 0;

    out = (in - last_in) / T;// + in;
    last_in = in;

    return out;
}
