#include "IST8310.h"

extern I2C_HandleTypeDef hi2c3;

static uint8_t ist8310_init_matrix[4][2] ={
    {0x0B , 0x08},
    {0x41 , 0x24},
    {0x42 , 0xC0},
    {0x0A , 0x0B},
}; 


void IST8310_init(void)
{
    static const uint8_t sleepTime = 50;
    static const uint8_t wait_time = 1;
    uint8_t ist8310_state[5];
    while(ist8310_state[4] != 0x10)
    {
        HAL_GPIO_WritePin(IST8310_Reset_GPIO_Port, IST8310_Reset_Pin, GPIO_PIN_RESET);
        osDelay(sleepTime);
        HAL_GPIO_WritePin(IST8310_Reset_GPIO_Port, IST8310_Reset_Pin, GPIO_PIN_SET);
        osDelay(sleepTime);
        HAL_I2C_Mem_Read(&hi2c3 , IST8310_IIC_ADDRESS <<1 , IST8310_REG_WHO_ADDRESS , I2C_MEMADD_SIZE_8BIT , &ist8310_state[4] , 1 , 10);
    }

    static int i;
    for(i = 0 ; i < 4 ; i++)
    {
        while(ist8310_state[i] != ist8310_init_matrix[i][1])
        {
            HAL_I2C_Mem_Write(&hi2c3 , IST8310_IIC_ADDRESS <<1 , ist8310_init_matrix[i][0] , I2C_MEMADD_SIZE_8BIT , &ist8310_init_matrix[i][1] , 1 , 10);
            osDelay(wait_time);
            HAL_I2C_Mem_Read(&hi2c3 , IST8310_IIC_ADDRESS <<1 , ist8310_init_matrix[i][0] , I2C_MEMADD_SIZE_8BIT , &ist8310_state[i] , 1 , 10);
            osDelay(wait_time);
        }
    }
}


void IST8310_data_read(float *ist8310_a , float *ist8310_b , float *ist8310_c , float *ist8310_temp)
{
    uint8_t ist8310_data_uint8[6];
    uint8_t ist8310_temp_uint8[2];
    int16_t temp_ist8310_data = 0;
    HAL_I2C_Mem_Read(&hi2c3 , IST8310_IIC_ADDRESS <<1 , IST8310_REG_PITCH_ADDRESS , I2C_MEMADD_SIZE_8BIT , &ist8310_data_uint8 , 6 , 100);
    temp_ist8310_data = (int16_t)((ist8310_data_uint8[1] << 8) | ist8310_data_uint8[0]);
    *ist8310_a = MAG_SEN * temp_ist8310_data;
    temp_ist8310_data = (int16_t)((ist8310_data_uint8[3] << 8) | ist8310_data_uint8[2]);
    *ist8310_b = MAG_SEN * temp_ist8310_data;
    temp_ist8310_data = (int16_t)((ist8310_data_uint8[5] << 8) | ist8310_data_uint8[4]);
    *ist8310_c = MAG_SEN * temp_ist8310_data;
    HAL_I2C_Mem_Read(&hi2c3 , IST8310_IIC_ADDRESS <<1 , IST8310_REG_TEMP_ADDRESS , I2C_MEMADD_SIZE_8BIT , &ist8310_temp_uint8 , 2 , 100);
    temp_ist8310_data = (int16_t)((ist8310_temp_uint8[1] << 8) | ist8310_temp_uint8[0]);
    *ist8310_temp = temp_ist8310_data;
}
   