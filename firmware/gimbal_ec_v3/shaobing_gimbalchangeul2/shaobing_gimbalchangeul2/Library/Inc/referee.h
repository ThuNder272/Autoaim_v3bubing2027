#include "main.h"
#include "crc_ref.h"
#include "string.h"
#include "fifo.h"

#ifndef REFEREE_H
#define REFEREE_H


#define USART_RX_BUF_LENGHT     24
#define REFEREE_FIFO_BUF_LENGTH 512

//#define HEADER_SOF 0xA5
#define REF_PROTOCOL_FRAME_MAX_SIZE         128

#define UART_MINI_PC_INFO_NAV_LEN 11
#define UART_MINI_PC_INFO_NAV_SEND_LEN 14

#define NAV_HEADER_SOF 0xA5
#define NAV_HEADER_EOF 0xFF

#define NAV_SEND_HEADER_SOF 0x53
#define NAV_SEND_HEADER_EOF 0x45


typedef struct __attribute__((packed))
{
  uint8_t sof;            
  int16_t x_speed;      
  int16_t y_speed;      
  uint16_t z_angle;
  int8_t mode;
  int8_t aim_mode;
  uint8_t goal;        
  uint8_t eof;
}data_miniPC_nav_t;

typedef struct __attribute__((packed))
{
  uint8_t sof;
  uint8_t nav_aim_ready;
  uint8_t gameprogress;
  uint16_t allyoutpost;
  uint16_t robot_current_HP;
  uint32_t sentrypos;
  uint16_t remaintime;
  uint8_t eof;
}data_miniPC_nav_send_t;

/*裁判系统回包结构体*/
void miniPC_nav_Init(void);
void uart_miniPC_nav_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
void uart_miniPC_nav_unpack_data(int n);
void uart_miniPC_nav_read_data(uint8_t *byte);
void uart_miniPC_nav_send_data(void);

#endif