#include "Data.h"
#include "Gimbal.h"
#include "chain_debug.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern imu_t imu1,imu2;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_c2g_chassis_t data_c2g_chassis;
extern data_miniPC_nav_t data_miniPC_nav;
extern data_miniPC_aim_t data_miniPC_aim;
extern data_miniPC_aim_send_t data_miniPC_aim_send;
extern data_miniPC_nav_send_t data_miniPC_nav_send;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern UART_HandleTypeDef huart1;

uint8_t a[4] = {0x01,0x02,0x03,0x04};
int m = 0;
int n = 0;
extern  int yaw_pos_zero;

void usart_printf(UART_HandleTypeDef *huart,const char*fmt,...)
{
#if AIM_PROTOCOL_V3
    if (huart == &huart1)
    {
        return;
    }
#endif
	static uint8_t tx_buf[256]={0};
	static va_list ap;
	static uint16_t len;
	va_start(ap,fmt);
	len=vsprintf((char*)tx_buf,fmt,ap);
	va_end(ap);
	HAL_UART_Transmit_DMA(huart,tx_buf,len);
}

void Data_Task()
{
    can_filter_init();
    //fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);
    //referee_Init(usart6_buf[0] , usart6_buf[1] , USART_RX_BUF_LENGHT);
    remote_control_init();
    miniPC_nav_Init();
    miniPC_aim_Init();
#if AIM_PROTOCOL_V3
    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t data_tick = 0u;
#endif
    while(1)
    {
#if AIM_PROTOCOL_V3
        v3_gimbal_status_snapshot_t v3_status = {0};
        const bool v3_status_available =
            v3_gimbal_status_snapshot(&v3_status);
        uart_miniPC_v3_process_rx();
#endif
        chain_debug_mark_data_loop();
        data_rc.RC_ctrl=get_remote_control_point();
        rc_read_data(&data_rc);
        //referee_unpack_fifo_data();
#if !AIM_PROTOCOL_V3
        uart_miniPC_aim_unpack_data(m);
#endif
        uart_miniPC_nav_unpack_data(n);
        uart_miniPC_nav_send_data();
        //usart_printf(&huart1,"%d,%d\n",);

        data_g2c_gimbal.c2c_info_gimbal_status = data_rc.status_gimbal;
        data_g2c_gimbal.c2c_info_ammo_status = data_rc.status_ammo;

        //if(data_miniPC_aim.aim_ready == 0)
        //{
        //    data_g2c_gimbal.c2c_info_yaw_aim_pos = data_rc.angle_yaw;
        //}
        //else if(data_miniPC_aim.aim_ready == 1)
        //{
        //    data_g2c_gimbal.c2c_info_yaw_aim_pos = data_rc.angle_yaw + (data_motor.yaw_motor_measure[0].ecd - yaw_pos_zero) / 22.75;
        //}
        
        data_g2c_gimbal.c2c_info_yaw_fre_pos = imu1.yaw * 100;
        data_g2c_gimbal.c2c_info_yaw_aim_pos = data_rc.angle_yaw * 100;
#if AIM_PROTOCOL_V3
        data_g2c_gimbal.c2c_info_gimbal_aim_status =
            v3_status_available &&
            (v3_status.state.status_flags &
             V3_STATUS_TARGET_ACTIVE) != 0u;
#else
        data_g2c_gimbal.c2c_info_gimbal_aim_status = data_miniPC_aim.aim_ready;
#endif
        data_g2c_gimbal.c2c_info_gimbal_goal = data_miniPC_nav.goal;

        data_g2c_chassis.c2c_info_chassis_status = data_rc.status_chassis;
        data_g2c_chassis.c2c_info_x_vel = data_rc.speed_x + data_miniPC_nav.x_speed * 10;
        data_g2c_chassis.c2c_info_y_vel = data_rc.speed_y + data_miniPC_nav.y_speed * 10;
        data_g2c_chassis.c2c_info_yaw_vel = data_rc.speed_yaw;
        data_g2c_chassis.c2c_info_chassis_nav_status = 0;//data_miniPC_nav.mode;
        data_miniPC_nav.z_angle = 0;

        const float fb_yaw_deg = (float)(data_motor.yaw_motor_measure[0].ecd - yaw_pos_zero) / 22.75f;
        const float fb_pitch_deg = data_motor.Pit_motor_measure.pos;
        data_miniPC_aim_send.pitch = float_2_uint(fb_pitch_deg, -180.0, 180.0, 16);
        data_miniPC_aim_send.yaw = float_2_uint(fb_yaw_deg, -180.0, 180.0, 16);
        data_miniPC_aim_send.sof = AIM_SEND_HEADER_SOF;
        data_miniPC_aim_send.eof = AIM_SEND_HEADER_EOF;
        data_miniPC_aim_send.mode = data_rc.status_gimbal;
        data_miniPC_aim_send.shoot = data_rc.status_ammo;

#if AIM_PROTOCOL_V3
        uart_miniPC_v3_send_scheduled(
            data_tick,
            v3_status_available ? &v3_status.state : NULL,
            v3_status.state_sample_time_us,
            v3_status_available ? &v3_status.telemetry : NULL);
#else
        // 0xAA 角度帧 + 0xAC 时延帧拼成一串发(一次 DMA 出去,不会丢帧)
        uart_miniPC_send_frames();
#endif
        
        data_miniPC_nav_send.sof = NAV_SEND_HEADER_SOF;
        data_miniPC_nav_send.eof = NAV_SEND_HEADER_EOF;
        data_miniPC_nav_send.nav_aim_ready = data_miniPC_aim.aim_ready;
        data_miniPC_nav_send.allyoutpost = data_c2g_chassis.allyoutposthp;
        data_miniPC_nav_send.robot_current_HP = data_c2g_chassis.currenthp;
        data_miniPC_nav_send.gameprogress = data_c2g_chassis.gameprogress;
        data_miniPC_nav_send.sentrypos = data_c2g_gimbal.sentrypos;
        data_miniPC_nav_send.remaintime = data_c2g_chassis.remaintime;

        //usart_printf(&huart6, "%d,%d,%d,%d,%d,%d,%d,%d\n", data_miniPC_aim.sof, data_miniPC_aim.aim_ready, data_miniPC_aim.fire_ready,  data_miniPC_aim.aim_yaw, data_miniPC_aim.aim_pitch, data_miniPC_aim.aim_x, data_miniPC_aim.aim_y, data_miniPC_aim.eof);
        //usart_printf(&huart6, "%d,%d\n", data_motor.yaw_motor_measure->ecd, data_rc.angle_yaw);
        
        g2c_send_data(&hcan2);

#if AIM_PROTOCOL_V3
        data_tick++;
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(5u));
#else
        osDelay(5);
#endif
    }
    
}
