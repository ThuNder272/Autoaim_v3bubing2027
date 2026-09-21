#include "CAN_receive.h"

extern data_motor_t data_motor;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_c2g_chassis_t data_c2g_chassis;
extern imu_t imu1, imu2;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0};

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
    {
        return;
    }
    if(hcan == &hcan1)
    {
        switch (rx_header.StdId)
        {
            //case CAN_YAW_MOTOR_ID:     DM_motor_fbdata(&data_motor.Yaw_motor_measure , rx_data);break;
            case CAN_PIT_MOTOR_ID:     DM_motor_fbdata(&data_motor.Pit_motor_measure , rx_data);break;
            case CAN_TRIGGER_MOTOR_ID: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[0] , rx_data);break;
            case CAN_AMMO1_MOTOR_ID:   DJ_motor_fbdata(&data_motor.Ammo_motor_measure[1] , rx_data);break;
            case CAN_AMMO2_MOTOR_ID:   DJ_motor_fbdata(&data_motor.Ammo_motor_measure[2] , rx_data);break;
            case CAN_YAW_2_MOTOR_ID:   DJ_motor_fbdata(&data_motor.yaw_motor_measure[0] , rx_data);break;
            case 0x03:    IMU_UpdateData(&imu2, rx_data);break;   

            default: break;
        }
    }
    else if(hcan == &hcan2)
    {
        switch (rx_header.StdId)
        {
            case C2G_GIMBAL_ID:  c2g_gimbal_fbdata(&data_c2g_gimbal , rx_data);break;
                //if (rx_header.DLC >= 4)
                //{
                //    c2g_gimbal_fbdata(&data_c2g_gimbal , rx_data);
                //}
                //break;
            case C2G_CHASSIS_ID:   c2g_chassis_fbdata(&data_c2g_chassis , rx_data);break;
            case 0x02:    IMU_UpdateData(&imu1, rx_data);break;

            default: break;
        }
    }
}

/**
  * @brief can过滤器初始化
  * @return none 
  */
void can_filter_init(void)
{

    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);


    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}
