#include "INS.h"
#include "V3McuTime.h"

data_ins_t data_ins = {0};

extern imu_t imu1,imu2;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

volatile uint8_t gyro_update_flag = 0;
volatile uint8_t accel_update_flag = 0;
volatile uint8_t temp_update_flag = 0;
volatile uint8_t mag_update_flag = 0;
volatile uint8_t imu_start_dma_flag = 0;

static TaskHandle_t INS_task_local_handler;

extern SPI_HandleTypeDef hspi1;

#define BMI088_BOARD_INSTALL_SPIN_MATRIX \    
    {0.0f, 1.0f, 0.0f},                  \  
    {-1.0f, 0.0f, 0.0f},                 \   
    {0.0f, 0.0f, 1.0f}                   \                    


#define IST8310_BOARD_INSTALL_SPIN_MATRIX\   
    {1.0f, 0.0f, 0.0f},                  \  
    {0.0f, 1.0f, 0.0f},                  \   
    {0.0f, 0.0f, 1.0f}                   \

uint8_t gyro_dma_rx_buf[8];
uint8_t gyro_dma_tx_buf[8] = {0x82,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

uint8_t accel_dma_rx_buf[9];
uint8_t accel_dma_tx_buf[9] = {0x92,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

uint8_t temp_dma_rx_buf[4];
uint8_t temp_dma_tx_buf[4] = {0xA2,0xFF,0xFF,0xFF};

bmi088_real_data_t bmi088_real_data;
float gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
float gyro_offset[3];
float gyro_cali_offset[3];

float accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
float accel_offset[3];
float accel_cali_offset[3];

ist8310_real_data_t ist8310_real_data;
float mag_scale_factor[3][3] = {IST8310_BOARD_INSTALL_SPIN_MATRIX};
float mag_offset[3];
float mag_cali_offset[3];

//加速度计低通滤波
static float accel_fliter_1[3] = {0.0f, 0.0f, 0.0f};
static float accel_fliter_2[3] = {0.0f, 0.0f, 0.0f};
static float accel_fliter_3[3] = {0.0f, 0.0f, 0.0f};
static const float fliter_num[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

float INS_gyro[3] = {0.0f, 0.0f, 0.0f};
static float INS_accel[3] = {0.0f, 0.0f, 0.0f};
static float INS_mag[3] = {0.0f, 0.0f, 0.0f};
static float INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
float INS_angle[3] = {0.0f, 0.0f, 0.0f};
static v3_sensor_snapshot_t INS_v3_sensor_snapshot = {0};
static bool INS_v3_sensor_snapshot_valid = false;

static const float timing_time = 0.001f;

/*
 * Caller holds the task critical section. Sampling the pending bit on both
 * sides of SysTick->VAL detects a counter reload before composing the time.
 * This requires the configured 1 kHz SysTick to run continuously (no tickless
 * idle); see the pure helper contract in V3McuTime.h.
 */
static uint32_t INS_get_mcu_time_us_locked(void)
{
    uint32_t current_value;
    bool pending_before;
    bool pending_after;
    uint32_t reload_value;
    uint32_t tick_ms;
    uint32_t time_us;

    do
    {
        tick_ms = HAL_GetTick();
        reload_value = SysTick->LOAD;
        pending_before = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
        current_value = SysTick->VAL;
        pending_after = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
    }
    while (v3_mcu_time_sample_needs_retry(
        pending_before, pending_after));

    if (!v3_mcu_time_from_systick(
            tick_ms,
            reload_value,
            current_value,
            pending_after,
            &time_us))
    {
        return tick_ms * 1000u;
    }
    return time_us;
}

static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);

//float INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};

void INS_Task(void const * argument)
{
    osDelay(7);

    IST8310_init();
    BMI088_init();

    float gyro_sum[3] = {0};
    const uint16_t cali_sample = 3000;
//
    for(uint16_t n = 0 ; n < cali_sample ; n++)
    {
       BMI088_read(&data_ins.gyro_p , &data_ins.gyro_y , &data_ins.gyro_r , &data_ins.accel_x , &data_ins.accel_y , &data_ins.accel_z , &data_ins.temp_imu);
       
       gyro_sum[0] += data_ins.gyro_p;
       gyro_sum[1] += data_ins.gyro_y;
       gyro_sum[2] += data_ins.gyro_r;
//
       osDelay(1);
    }

    gyro_offset[0] = -gyro_sum[0] / cali_sample;
    gyro_offset[1] = -gyro_sum[1] / cali_sample;
    gyro_offset[2] = -gyro_sum[2] / cali_sample;
//
    gyro_cali_offset[0] = gyro_offset[0];
    gyro_cali_offset[1] = gyro_offset[1];
    gyro_cali_offset[2] = gyro_offset[2];

    imu_cali_slove(INS_gyro, INS_accel, INS_mag, data_ins);

    BMI088_read(&data_ins.gyro_p , &data_ins.gyro_y , &data_ins.gyro_r , &data_ins.accel_x , &data_ins.accel_y , &data_ins.accel_z , &data_ins.temp_imu);
    //AHRS_init(INS_quat , data_ins.accel_x , data_ins.accel_y , data_ins.accel_z , data_ins.ist8310_a , data_ins.ist8310_b , data_ins.ist8310_c);
    AHRS_init(INS_quat, INS_accel[0], INS_accel[1], INS_accel[2], INS_mag[0], INS_mag[1], INS_mag[2]);
    //imu_cali_slove(INS_gyro, INS_accel, INS_mag, data_ins);

    accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];

    INS_task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
    
    SPI1_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, 8);
    imu_start_dma_flag = 1;
    while(1)
    {
        //IMU_RequestData(&hcan2, 0x01, 3);
        //osDelay(7);

        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS)
        {
        }
        if(gyro_update_flag & (1 << 3))
        {
            gyro_update_flag &= ~(1 << 3);
            BMI088_gyro_read(gyro_dma_rx_buf + 1 , &data_ins.gyro_p , &data_ins.gyro_y , &data_ins.gyro_r);
        }

        if(accel_update_flag & (1 << 2))
        {
            accel_update_flag &= ~(1 << 2);
            BMI088_accel_read(accel_dma_rx_buf + 2, &data_ins.accel_x , &data_ins.accel_y , &data_ins.accel_z , &data_ins.data_time);
        }

        if(temp_update_flag & (1 << 2))
        {
            temp_update_flag &= ~(1 << 2);
            BMI088_temperature_read(temp_dma_rx_buf + 2 , &data_ins.temp_imu);
        }

        imu_cali_slove(INS_gyro, INS_accel, INS_mag, data_ins);

        //加速度计低通滤波
        accel_fliter_1[0] = accel_fliter_2[0];
        accel_fliter_2[0] = accel_fliter_3[0];

        accel_fliter_3[0] = accel_fliter_2[0] * fliter_num[0] + accel_fliter_1[0] * fliter_num[1] + INS_accel[0] * fliter_num[2];

        accel_fliter_1[1] = accel_fliter_2[1];
        accel_fliter_2[1] = accel_fliter_3[1];

        accel_fliter_3[1] = accel_fliter_2[1] * fliter_num[0] + accel_fliter_1[1] * fliter_num[1] + INS_accel[1] * fliter_num[2];

        accel_fliter_1[2] = accel_fliter_2[2];
        accel_fliter_2[2] = accel_fliter_3[2];

        accel_fliter_3[2] = accel_fliter_2[2] * fliter_num[0] + accel_fliter_1[2] * fliter_num[1] + INS_accel[2] * fliter_num[2];

        AHRS_update(INS_quat, timing_time, INS_gyro, accel_fliter_3, INS_mag);
        taskENTER_CRITICAL();
        INS_v3_sensor_snapshot.q_earth_from_sensor.w = INS_quat[0];
        INS_v3_sensor_snapshot.q_earth_from_sensor.x = INS_quat[1];
        INS_v3_sensor_snapshot.q_earth_from_sensor.y = INS_quat[2];
        INS_v3_sensor_snapshot.q_earth_from_sensor.z = INS_quat[3];
        INS_v3_sensor_snapshot.gyro_sensor_rad_s.x = INS_gyro[0];
        INS_v3_sensor_snapshot.gyro_sensor_rad_s.y = INS_gyro[1];
        INS_v3_sensor_snapshot.gyro_sensor_rad_s.z = INS_gyro[2];
        INS_v3_sensor_snapshot.sample_time_us = INS_get_mcu_time_us_locked();
        INS_v3_sensor_snapshot_valid = true;
        taskEXIT_CRITICAL();
        //MahonyAHRSupdate(INS_quat , data_ins.gyro_p , data_ins.gyro_y , data_ins.gyro_r , data_ins.accel_x , data_ins.accel_y , data_ins.accel_z , data_ins.ist8310_a , data_ins.ist8310_b , data_ins.ist8310_c);
        //MahonyAHRSupdate(INS_quat , INS_gyro[0] , INS_gyro[1] , INS_gyro[2] , INS_accel[0] , INS_accel[1] , INS_accel[2] , INS_mag[0] , INS_mag[1] , INS_mag[2]);
        //MahonyAHRSupdateIMU(INS_quat , data_ins.gyro_p , data_ins.gyro_y , data_ins.gyro_r , data_ins.accel_x , data_ins.accel_y , data_ins.accel_z);

        //data_ins.gyro_p = INS_gyro[0];
        //data_ins.gyro_y = INS_gyro[1];
        //data_ins.gyro_r = INS_gyro[2];
//
        //data_ins.accel_x = INS_accel[0];
        //data_ins.accel_y = INS_accel[1];
        //data_ins.accel_z = INS_accel[2];
//
        //data_ins.ist8310_a = INS_mag[0];
        //data_ins.ist8310_b = INS_mag[1];
        //data_ins.ist8310_c = INS_mag[2];

        get_angle(INS_quat , INS_angle + 0 , INS_angle + 1 , INS_angle + 2);

        data_ins.yaw = INS_angle[0];
        data_ins.pitch = INS_angle[1];
        data_ins.roll = INS_angle[2];
        //data_ins.yaw = -data_ins.yaw;
        //data_ins.pitch = -data_ins.pitch;
    }
}

static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] = data_ins.gyro_p * gyro_scale_factor[i][0] + data_ins.gyro_y * gyro_scale_factor[i][1] + data_ins.gyro_r * gyro_scale_factor[i][2] + gyro_offset[i];
        //gyro[i] = data_ins.gyro_p * gyro_scale_factor[i][0] + data_ins.gyro_y * gyro_scale_factor[i][1] + data_ins.gyro_r * gyro_scale_factor[i][2];
        accel[i] = data_ins.accel_x * accel_scale_factor[i][0] + data_ins.accel_y * accel_scale_factor[i][1] + data_ins.accel_z * accel_scale_factor[i][2] + accel_offset[i];
        mag[i] = data_ins.ist8310_a * mag_scale_factor[i][0] + data_ins.ist8310_b * mag_scale_factor[i][1] + data_ins.ist8310_c * mag_scale_factor[i][2] + mag_offset[i];
    }
}

void gyro_offset_calc(float gyro_offset[3], float gyro[3], uint16_t *offset_time_count)
{
    if (gyro_offset == NULL || gyro == NULL || offset_time_count == NULL)
    {
        return;
    }

        gyro_offset[0] = gyro_offset[0] - 0.0003f * gyro[0];
        gyro_offset[1] = gyro_offset[1] - 0.0003f * gyro[1];
        gyro_offset[2] = gyro_offset[2] - 0.0003f * gyro[2];
        (*offset_time_count)++;
}

void INS_cali_gyro(float cali_scale[3], float cali_offset[3], uint16_t *time_count)
{
        if( *time_count == 0)
        {
            gyro_offset[0] = gyro_cali_offset[0];
            gyro_offset[1] = gyro_cali_offset[1];
            gyro_offset[2] = gyro_cali_offset[2];
        }
        gyro_offset_calc(gyro_offset, INS_gyro, time_count);

        cali_offset[0] = gyro_offset[0];
        cali_offset[1] = gyro_offset[1];
        cali_offset[2] = gyro_offset[2];
        cali_scale[0] = 1.0f;
        cali_scale[1] = 1.0f;
        cali_scale[2] = 1.0f;

}

void INS_set_cali_gyro(float cali_scale[3], float cali_offset[3])
{
    gyro_cali_offset[0] = cali_offset[0];
    gyro_cali_offset[1] = cali_offset[1];
    gyro_cali_offset[2] = cali_offset[2];
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

const float *get_INS_quat_point(void)
{
    return INS_quat;
}

bool INS_GetV3SensorSnapshot(v3_sensor_snapshot_t *out)
{
    bool available;

    if (out == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    available = INS_v3_sensor_snapshot_valid;
    if (available)
    {
        *out = INS_v3_sensor_snapshot;
    }
    taskEXIT_CRITICAL();
    return available;
}

const float *get_INS_angle_point(void)
{
    return INS_angle;
}

extern const float *get_gyro_data_point(void)
{
    return INS_gyro;
}

extern const float *get_accel_data_point(void)
{
    return INS_accel;
}

extern const float *get_mag_data_point(void)
{
    return INS_mag;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == INT1_ACCEL_Pin)
    {
        accel_update_flag |= 1 << 0;
        temp_update_flag |= 1 << 0;
        if(imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    else if(GPIO_Pin == INT1_GYRO_Pin)
    {
        gyro_update_flag |= 1 << 0;
        if(imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    else if(GPIO_Pin == IST8310_DataReady_Pin)
    {
        mag_update_flag |= 1 << 0;

        if(mag_update_flag &= 1 << 0)
        {
            mag_update_flag &= ~(1<< 0);
            mag_update_flag |= (1 << 1);

            IST8310_data_read(&data_ins.ist8310_a , &data_ins.ist8310_b , &data_ins.ist8310_c , &data_ins.temp_ist8310); 
        }
    }
    else if(GPIO_Pin == GPIO_PIN_0)
    {
        //wake up the task
        //唤醒任务
        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        {
            static BaseType_t xHigherPriorityTaskWoken;
            vTaskNotifyGiveFromISR(INS_task_local_handler, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

static void imu_cmd_spi_dma(void)
{
    UBaseType_t uxSavedInterruptStatus;
    uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();

    //开启陀螺仪的DMA传输
    if( (gyro_update_flag & (1 << 0) ) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
    && !(accel_update_flag & (1 << 1)) && !(temp_update_flag & (1 << 1)))
    {
        gyro_update_flag &= ~(1 << 0);
        gyro_update_flag |= (1 << 1);

        HAL_GPIO_WritePin(BMI088_Gyro_GPIO_Port, BMI088_Gyro_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, 8);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    //开启加速度计的DMA传输
    if((accel_update_flag & (1 << 0)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
    && !(gyro_update_flag & (1 << 1)) && !(temp_update_flag & (1 << 1)))
    {
        accel_update_flag &= ~(1 << 0);
        accel_update_flag |= (1 << 1);

        HAL_GPIO_WritePin(BMI088_Accel_GPIO_Port, BMI088_Accel_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)accel_dma_tx_buf, (uint32_t)accel_dma_rx_buf, 9);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    
    if((temp_update_flag & (1 << 0)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
    && !(gyro_update_flag & (1 << 1)) && !(accel_update_flag & (1 << 1)))
    {
        temp_update_flag &= ~(1 << 0);
        temp_update_flag |= (1 << 1);

        HAL_GPIO_WritePin(BMI088_Accel_GPIO_Port, BMI088_Accel_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)temp_dma_tx_buf, (uint32_t)temp_dma_rx_buf, 4);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
}

void DMA2_Stream2_IRQHandler(void)
{

    if(__HAL_DMA_GET_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));

        //gyro read over
        //陀螺仪读取完毕
        if(gyro_update_flag & (1 << 1))
        {
            gyro_update_flag &= ~(1 << 1);
            gyro_update_flag |= (1 << 2);

            HAL_GPIO_WritePin(BMI088_Gyro_GPIO_Port, BMI088_Gyro_Pin, GPIO_PIN_SET);
        }

        //accel read over
        //加速度计读取完毕
        if(accel_update_flag & (1 << 1))
        {
            accel_update_flag &= ~(1 << 1);
            accel_update_flag |= (1 << 2);

            HAL_GPIO_WritePin(BMI088_Accel_GPIO_Port, BMI088_Accel_Pin, GPIO_PIN_SET);
        }
        //temperature read over
        //温度读取完毕
        if(temp_update_flag & (1 << 1))
        {
            temp_update_flag &= ~(1 << 1);
            temp_update_flag |= (1 << 2);

            HAL_GPIO_WritePin(BMI088_Accel_GPIO_Port, BMI088_Accel_Pin, GPIO_PIN_SET);
        }

        imu_cmd_spi_dma();

        if(gyro_update_flag & (1 << 2))
        {
            gyro_update_flag &= ~(1 << 2);
            gyro_update_flag |= (1 << 3);
            __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);
        }
    }
}