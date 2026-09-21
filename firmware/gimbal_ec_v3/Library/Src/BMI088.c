#include "BMI088.h"

extern SPI_HandleTypeDef hspi1;
extern DMA_HandleTypeDef hdma_spi1_rx;
extern DMA_HandleTypeDef hdma_spi1_tx;

#define BMI088_accel_write_single_reg(reg, data)        \
    {                                                   \
        HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 0);      \                
        BMI088_write_single_reg((reg) , (data));        \
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, 1);        \              
    }               
#define BMI088_accel_read_single_reg(reg, data)         \
    {                                                   \
        HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 0);      \               
        BMI088_read_write_byte((reg) | 0x80);           \
        BMI088_read_write_byte(0x55);                   \
        (data) = BMI088_read_write_byte(0x55);          \
        HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 1);      \               
    }
#define BMI088_accel_read_muli_reg(reg, data, len)      \
    {                                                   \
        HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 0);      \                  
        BMI088_read_write_byte((reg) | 0x80);           \
        BMI088_read_muli_reg(reg, data, len);           \
        HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 1);      \                  
    }
#define BMI088_gyro_write_single_reg(reg, data)         \
    {                                                   \
        HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 0);      \               
        BMI088_write_single_reg((reg), (data));         \
        HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 1);      \                
    }
#define BMI088_gyro_read_single_reg(reg, data)          \
    {                                                   \
        HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 0);      \                
        BMI088_read_single_reg((reg), &(data));         \
        HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 1);      \                
    }
#define BMI088_gyro_read_muli_reg(reg, data, len)       \
    {                                                   \
        HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 0);      \
        BMI088_read_muli_reg((reg), (data), (len));     \
        HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 1);      \                    
    }


static void BMI088_write_single_reg(uint8_t reg, uint8_t data);
static void BMI088_read_single_reg(uint8_t reg, uint8_t *return_data);
static void BMI088_read_muli_reg(uint8_t reg, uint8_t *buf, uint8_t len);


void BMI088_init(void)
{
    bmi088_accel_init();
    bmi088_gyro_init();
}

static uint8_t write_BMI088_accel_reg_data_error[6][3] =
    {
        {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, BMI088_ACC_PWR_CTRL_ERROR},
        {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, BMI088_ACC_PWR_CONF_ERROR},
        {BMI088_ACC_CONF,  BMI088_ACC_NORMAL| BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set, BMI088_ACC_CONF_ERROR},
        {BMI088_ACC_RANGE, BMI088_ACC_RANGE_3G, BMI088_ACC_RANGE_ERROR},
        {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, BMI088_INT1_IO_CTRL_ERROR},
        {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR}

};

static uint8_t write_BMI088_gyro_reg_data_error[6][3] =
    {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088_GYRO_RANGE_ERROR},
        {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set, BMI088_GYRO_BANDWIDTH_ERROR},
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088_GYRO_LPM1_ERROR},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088_GYRO_CTRL_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW, BMI088_GYRO_INT3_INT4_IO_CONF_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088_GYRO_INT3_INT4_IO_MAP_ERROR}

};

void bmi088_accel_init(void)
{
    uint8_t res = 0;
    uint8_t write_reg_num = 0;
    
    while(res != BMI088_ACC_CHIP_ID_VALUE)
    {
        BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        BMI088_accel_write_single_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
        BMI088_delay_ms(BMI088_LONG_DELAY_TIME);

        BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        BMI088_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    }

    for (write_reg_num = 0; write_reg_num < 6; write_reg_num++)
    {
        while(res != write_BMI088_accel_reg_data_error[write_reg_num][1])
        {
            BMI088_accel_write_single_reg(write_BMI088_accel_reg_data_error[write_reg_num][0], write_BMI088_accel_reg_data_error[write_reg_num][1]);
            BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

            BMI088_accel_read_single_reg(write_BMI088_accel_reg_data_error[write_reg_num][0], res);
            BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        }
    }
}


void bmi088_gyro_init(void)
{
    uint8_t write_reg_num = 0;
    uint8_t res = 0;

    while(res != BMI088_GYRO_CHIP_ID_VALUE)
    {

        BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        BMI088_gyro_write_single_reg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
        BMI088_delay_ms(BMI088_LONG_DELAY_TIME);

        BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        BMI088_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
        BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    }
    
    for (write_reg_num = 0; write_reg_num < 6; write_reg_num++)
    {
        while(res != write_BMI088_gyro_reg_data_error[write_reg_num][1])
        {
            BMI088_gyro_write_single_reg(write_BMI088_gyro_reg_data_error[write_reg_num][0], write_BMI088_gyro_reg_data_error[write_reg_num][1]);
            BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);

            BMI088_gyro_read_single_reg(write_BMI088_gyro_reg_data_error[write_reg_num][0], res);
            BMI088_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        }
    }
}

void BMI088_read(float *gyro_p , float *gyro_y , float *gyro_r , float *accel_x , float *accel_y , float *accel_z , float *temperate)
{
    uint8_t buf[8] = {0, 0, 0, 0, 0, 0};
    int16_t bmi088_raw_temp;

    BMI088_accel_read_muli_reg(0x12, buf, 6);
    
    bmi088_raw_temp = (int16_t)((buf[1]) << 8) | buf[0];
    *accel_x = bmi088_raw_temp * BMI088_ACCEL_3G_SEN;
    bmi088_raw_temp = (int16_t)((buf[3]) << 8) | buf[2];
    *accel_y = bmi088_raw_temp * BMI088_ACCEL_3G_SEN;
    bmi088_raw_temp = (int16_t)((buf[5]) << 8) | buf[4];
    *accel_z = bmi088_raw_temp * BMI088_ACCEL_3G_SEN;
    
    BMI088_gyro_read_muli_reg(BMI088_GYRO_CHIP_ID, buf, 8);
    if(buf[0] == BMI088_GYRO_CHIP_ID_VALUE)
    {
        bmi088_raw_temp = (int16_t)((buf[3]) << 8) | buf[2];
        *gyro_p = bmi088_raw_temp * BMI088_GYRO_2000_SEN;
        bmi088_raw_temp = (int16_t)((buf[5]) << 8) | buf[4];
        *gyro_y = bmi088_raw_temp * BMI088_GYRO_2000_SEN;
        bmi088_raw_temp = (int16_t)((buf[7]) << 8) | buf[6];
        *gyro_r = bmi088_raw_temp * BMI088_GYRO_2000_SEN;
    }
    BMI088_accel_read_muli_reg(0x22, buf, 2);
    
    bmi088_raw_temp = (int16_t)((buf[0] << 3) | (buf[1] >> 5));

    if (bmi088_raw_temp > 1023)
    {
        bmi088_raw_temp -= 2048;
    }
    
    *temperate = bmi088_raw_temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
}

void BMI088_gyro_read(uint8_t *rx_buf , float *gyro_p , float *gyro_y , float *gyro_r)
{
    int16_t bmi088_raw_temp;
    bmi088_raw_temp = (int16_t)((rx_buf[1]) << 8) | rx_buf[0];
    *gyro_p = bmi088_raw_temp * BMI088_GYRO_2000_SEN;
    bmi088_raw_temp = (int16_t)((rx_buf[3]) << 8) | rx_buf[2];
    *gyro_y = bmi088_raw_temp * BMI088_GYRO_2000_SEN;
    bmi088_raw_temp = (int16_t)((rx_buf[5]) << 8) | rx_buf[4];
    *gyro_r = bmi088_raw_temp * BMI088_GYRO_2000_SEN;
}


void BMI088_accel_read(uint8_t *rx_buf , float *accel_x , float *accel_y , float *accel_z , float *time)
{
    int16_t bmi088_raw_temp;
    uint32_t sensor_time;
    bmi088_raw_temp = (int16_t)((rx_buf[1]) << 8) | rx_buf[0];
    *accel_x = bmi088_raw_temp * BMI088_ACCEL_3G_SEN;
    bmi088_raw_temp = (int16_t)((rx_buf[3]) << 8) | rx_buf[2];
    *accel_y = bmi088_raw_temp * BMI088_ACCEL_3G_SEN;
    bmi088_raw_temp = (int16_t)((rx_buf[5]) << 8) | rx_buf[4];
    *accel_z = bmi088_raw_temp * BMI088_ACCEL_3G_SEN;
    sensor_time = (uint32_t)((rx_buf[8] << 16) | (rx_buf[7] << 8) | rx_buf[6]);
    *time = sensor_time * 39.0625f;

}


void BMI088_temperature_read(uint8_t *rx_buf , float *temperate)
{
    int16_t bmi088_raw_temp;
    bmi088_raw_temp = (int16_t)((rx_buf[0] << 3) | (rx_buf[1] >> 5));

    if (bmi088_raw_temp > 1023)
    {
        bmi088_raw_temp -= 2048;
    }
    *temperate = bmi088_raw_temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;

}


static void BMI088_write_single_reg(uint8_t reg, uint8_t data)
{
    BMI088_read_write_byte(reg);
    BMI088_read_write_byte(data);
}

static void BMI088_read_single_reg(uint8_t reg, uint8_t *return_data)
{
    BMI088_read_write_byte(reg | 0x80);
    *return_data = BMI088_read_write_byte(0x55);
}


static void BMI088_read_muli_reg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    BMI088_read_write_byte(reg | 0x80);

    while (len != 0)
    {

        *buf = BMI088_read_write_byte(0x55);
        buf++;
        len--;
    }
}


uint8_t BMI088_read_write_byte(uint8_t txdata)
{
    uint8_t rx_data;
    HAL_SPI_TransmitReceive(&hspi1, &txdata, &rx_data, 1, 1000);
    return rx_data;
}


void BMI088_delay_ms(uint16_t ms)
{
    while(ms--)
    {
        BMI088_delay_us(1000);
    }
}

void BMI088_delay_us(uint16_t us)
{

    uint32_t ticks = 0;
    uint32_t told = 0;
    uint32_t tnow = 0;
    uint32_t tcnt = 0;
    uint32_t reload = 0;
    reload = SysTick->LOAD;
    ticks = us * 168;
    told = SysTick->VAL;
    while (1)
    {
        tnow = SysTick->VAL;
        if (tnow != told)
        {
            if (tnow < told)
            {
                tcnt += told - tnow;
            }
            else
            {
                tcnt += reload - tnow + told;
            }
            told = tnow;
            if (tcnt >= ticks)
            {
                break;
            }
        }
    }
}


void SPI1_DMA_init(uint32_t tx_buf , uint32_t rx_buf , uint16_t num)
{
    SET_BIT(hspi1.Instance->CR2, SPI_CR2_TXDMAEN);
    SET_BIT(hspi1.Instance->CR2, SPI_CR2_RXDMAEN);

    __HAL_SPI_ENABLE(&hspi1);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_spi1_rx);
    
    while(hdma_spi1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_rx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_spi1_rx, DMA_LISR_TCIF2);

    hdma_spi1_rx.Instance->PAR = (uint32_t) & (SPI1->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_spi1_rx.Instance->M0AR = (uint32_t)(rx_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_spi1_rx, num);

    __HAL_DMA_ENABLE_IT(&hdma_spi1_rx, DMA_IT_TC);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_spi1_tx);
    
    while(hdma_spi1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_tx);
    }


    __HAL_DMA_CLEAR_FLAG(&hdma_spi1_tx, DMA_LISR_TCIF3);

    hdma_spi1_tx.Instance->PAR = (uint32_t) & (SPI1->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_spi1_tx.Instance->M0AR = (uint32_t)(tx_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_spi1_tx, num);


}


void SPI1_DMA_enable(uint32_t tx_buf, uint32_t rx_buf, uint16_t ndtr)
{
    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_spi1_rx);
    __HAL_DMA_DISABLE(&hdma_spi1_tx);
    while(hdma_spi1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_rx);
    }
    while(hdma_spi1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_tx);
    }
    //clear flag
    //清除标志位
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_HT_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_TE_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_DME_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_FE_FLAG_INDEX(hspi1.hdmarx));

    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_HT_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_TE_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_DME_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_FE_FLAG_INDEX(hspi1.hdmatx));
    //set memory address
    //设置数据地址
    hdma_spi1_rx.Instance->M0AR = rx_buf;
    hdma_spi1_tx.Instance->M0AR = tx_buf;
    //set data length
    //设置数据长度
    __HAL_DMA_SET_COUNTER(&hdma_spi1_rx, ndtr);
    __HAL_DMA_SET_COUNTER(&hdma_spi1_tx, ndtr);
    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_spi1_rx);
    __HAL_DMA_ENABLE(&hdma_spi1_tx);
}



