#include "referee.h"

uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];

data_miniPC_nav_t data_miniPC_nav = {0};
data_miniPC_nav_send_t data_miniPC_nav_send = {0};

uint8_t nav_mode = 0;

extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;

void miniPC_nav_Init(void)
{
    uart_miniPC_nav_Init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
    // uart_miniPC_send_Init(usart1_send_buf[0], usart1_send_buf[1], UART_TX_BUF_LENGHT);
    //fifo_s_init(&uart_miniPC_fifo, uart_miniPC_fifo_buf, UART_MINIPC_FIFO_BUF_LENGTH);
}

void uart_miniPC_nav_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    //enable the DMA transfer for the receiver and tramsmit request
    //使能DMA串口接收和发送
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAT);

    //enalbe idle interrupt
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);



    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_rx);
    
    while(hdma_usart6_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_rx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_usart6_rx, DMA_LISR_TCIF1);

    hdma_usart6_rx.Instance->PAR = (uint32_t) & (USART6->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_usart6_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    //memory buffer 2
    //内存缓冲区2
    hdma_usart6_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_usart6_rx, dma_buf_num);

    //enable double memory buffer
    //使能双缓冲区
    SET_BIT(hdma_usart6_rx.Instance->CR, DMA_SxCR_DBM);

    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart6_rx);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_tx);

    while(hdma_usart6_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_tx);
    }

    hdma_usart6_tx.Instance->PAR = (uint32_t) & (USART6->DR);
}

void uart_miniPC_nav_read_data(uint8_t *frame)
{
    memcpy(&data_miniPC_nav, frame, sizeof(data_miniPC_nav_t));
}

void uart_miniPC_nav_unpack_data(int n)
{
    for (int i = 0; i < sizeof(data_miniPC_nav); i++)
    {
        if (i + sizeof(data_miniPC_nav) < USART_RX_BUF_LENGHT)
        {
            if (usart6_buf[n][i] == NAV_HEADER_SOF && usart6_buf[n][i + sizeof(data_miniPC_nav) - 1] == NAV_HEADER_EOF)
            {
                uart_miniPC_nav_read_data(usart6_buf[0]);
                nav_mode = 1;
            }
        }
    }
}

void uart_miniPC_nav_send_data(void)
{
    if (nav_mode == 1)
    {
        HAL_UART_Transmit_DMA(&huart6, (const uint8_t *)&data_miniPC_nav_send, UART_MINI_PC_INFO_NAV_SEND_LEN);
        nav_mode = 0;
    }
}

void USART6_IRQHandler(void)
{
    static volatile uint8_t res;
    HAL_UART_IRQHandler(&huart6);
    if(USART6->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);

        static uint16_t this_time_rx_len = 0;

        if ((huart6.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(huart6.hdmarx);
            //this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
            __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
            huart6.hdmarx->Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(huart6.hdmarx);
            uart_miniPC_nav_unpack_data(0);
            //fifo_s_puts(&referee_fifo, (char*)usart6_buf[0], this_time_rx_len);
        }
        else
        {
            __HAL_DMA_DISABLE(huart6.hdmarx);
            //this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
            __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
            huart6.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(huart6.hdmarx);
            uart_miniPC_nav_unpack_data(1);
            //fifo_s_puts(&referee_fifo, (char*)usart6_buf[1], this_time_rx_len);
        }

        if (this_time_rx_len > 0)
        {
            uart_miniPC_nav_send_data();
        }
    }
}
