#include "main.h"
#include "fifo.h"
#include "referee.h"

#ifndef UART_MINIPC
#define UART_MINIPC


//#define UART_MINI_PC_INFO_NAV_LEN 8
#define UART_MINI_PC_INFO_AIM_LEN 12
#define UART_MINI_PC_INFO_AIM_SEND_LEN 12
//#define UART_MINI_PC_INFO_NAV_SEND_LEN 11


#define UART_RX_BUF_LENGHT     24
#define UART_MINIPC_FIFO_BUF_LENGTH 512
#define UART_PROTOCOL_FRAME_MAX_SIZE      128

#define UART_TX_BUF_LENGHT     256


//#define NAV_HEADER_SOF 0xA5
//#define NAV_HEADER_EOF 0x44

#define AIM_HEADER_SOF 0x43
#define AIM_HEADER_EOF 0xFF

#define AIM_SEND_HEADER_SOF 0xAA//0x53
#define AIM_SEND_HEADER_EOF 0xBB//0x45

//#define NAV_SEND_HEADER_SOF 0x11
//#define NAV_SEND_HEADER_EOF 0x22


typedef enum 
{
  STEP_FIRST = 0,
  STEP_SOF = 1,
  STEP_LEN = 2,
  STEP_EOF = 3,
} unpack_step_e;

typedef struct __attribute__((packed)) 
{
  uint8_t        protocol_packet[UART_PROTOCOL_FRAME_MAX_SIZE];
  unpack_step_e  unpack_step;
  uint16_t       index;
}unpack_data_t;

typedef struct __attribute__((packed))
{
  uint8_t sof;            //0x43
  uint8_t aim_ready;
  uint8_t fire_ready;
  int16_t aim_yaw;
  int16_t aim_pitch;
  int16_t aim_x;
  int16_t aim_y;
  uint8_t eof;            //0x44
}data_miniPC_aim_t;

//typedef struct __attribute__((packed))
//{
//  uint8_t sof;            
//  int16_t x_speed;      
//  int16_t y_speed;      
//  uint16_t z_angle;        
//  uint8_t eof;
//}data_miniPC_nav_t;

typedef struct __attribute__((packed))
{
  uint8_t sof;                          
  uint8_t mode;                   
  uint16_t yaw;    
  uint16_t pitch;
  uint8_t shoot;
  uint32_t time;          
  uint8_t eof;
}data_miniPC_aim_send_t;

//typedef struct __attribute__((packed))
//{
//  uint8_t sof;
//  uint8_t nav_aim_ready;
//  uint16_t red_outpost;
//  uint16_t blue_outpost;
//  uint16_t remain_time;
//  uint16_t robot_current_HP;
//  uint8_t eof;
//}data_miniPC_nav_send_t;



void miniPC_aim_Init(void);
void uart_miniPC_aim_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
void uart_miniPC_aim_unpack_data(int n);
void uart_miniPC_aim_read_data(uint8_t *byte);
void uart_miniPC_aim_send_data(void);
int float_2_uint(float x , float x_min , float x_max , int bits);

typedef struct
{
    float Q;  // 过程噪声协方差（系统预测不确定性，建议0.001~0.1）
    float R;  // 测量噪声协方差（传感器测量不确定性，建议0.1~10）
    float P;  // 估计误差协方差（自动更新）
    float K;  // 卡尔曼增益（自动计算）
    float x;  // 当前最优估计值
    uint8_t inited; // 是否已初始化（防止0/0导致NaN）
} KalmanFilter_t;

// 默认参数：Q=0.02（跟踪较快），R=0.5（中等信任测量）
#define KALMAN_Q_DEFAULT  0.02f
#define KALMAN_R_DEFAULT  0.5f

extern KalmanFilter_t kf_yaw;    // yaw轴卡尔曼滤波器
extern KalmanFilter_t kf_pitch;  // pitch轴卡尔曼滤波器

extern void  Kalman_Init(KalmanFilter_t *kf, float Q, float R, float init_val);
extern float Kalman_Update(KalmanFilter_t *kf, float measurement);

#endif
