#ifndef UART_MINIPC
#define UART_MINIPC

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "V3CommandMailbox.h"
#include "V3EpochReset.h"
#include "gimbal_v3_wire.h"

#ifndef V3_UART_HOST_TEST
#include "main.h"
#include "fifo.h"
#include "referee.h"
#endif

#ifndef AIM_PROTOCOL_V3
#define AIM_PROTOCOL_V3 0
#endif

#define UART_MINI_PC_INFO_AIM_LEN 16u
#define AIM_HEADER_SOF 0x43u
#define AIM_HEADER_EOF 0xFFu

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t (*uart_minipc_irq_time_callback_t)(void *context);
typedef void (*uart_minipc_irq_handler_callback_t)(void *context);

typedef struct
{
  bool idle_pending;
  uint32_t received_at_us;
} uart_minipc_irq_entry_t;

uart_minipc_irq_entry_t uart_miniPC_irq_enter(
  bool idle_pending,
  uart_minipc_irq_time_callback_t capture_time,
  uart_minipc_irq_handler_callback_t generic_handler,
  void *context);

typedef struct
{
  uint32_t frames_decoded;
  uint32_t reference_frames;
  uint32_t references_published;
  uint32_t sync_requests_queued;
} v3_uart_feed_result_t;

typedef void (*v3_uart_sync_request_callback_t)(
  const gimbal_v3_sync_request_t *request,
  uint32_t received_at_us,
  void *context);

v3_uart_feed_result_t v3_uart_feed_stream(
  gimbal_v3_parser_t *parser,
  v3_command_mailbox_t *mailbox,
  const uint8_t *bytes,
  size_t size,
  uint32_t received_at_us,
  bool references_active,
  v3_uart_sync_request_callback_t queue_sync,
  void *queue_context);

typedef enum
{
  V3_UART_TX_NONE = 0,
  V3_UART_TX_STATE,
  V3_UART_TX_SYNC_RESPONSE,
  V3_UART_TX_TELEMETRY
} v3_uart_tx_kind_t;

typedef struct
{
  bool state_pending;
  bool telemetry_pending;
  uint8_t sync_streak;
  uint32_t state_coalesced_count;
  uint32_t telemetry_coalesced_count;
} v3_uart_tx_dispatcher_t;

void v3_uart_tx_dispatcher_init(v3_uart_tx_dispatcher_t *dispatcher);
void v3_uart_tx_dispatcher_note_tick(
  v3_uart_tx_dispatcher_t *dispatcher, uint32_t tick);
v3_uart_tx_kind_t v3_uart_tx_dispatcher_peek(
  const v3_uart_tx_dispatcher_t *dispatcher, bool sync_pending);
void v3_uart_tx_dispatcher_accept(
  v3_uart_tx_dispatcher_t *dispatcher, v3_uart_tx_kind_t accepted);

bool uart_miniPC_legacy_find_aim_frame(
  const uint8_t *bytes,
  size_t size,
  size_t start,
  size_t *offset);

#ifndef V3_UART_HOST_TEST

//#define UART_MINI_PC_INFO_NAV_LEN 8
#define UART_MINI_PC_INFO_AIM_SEND_LEN 8
#define UART_MINI_PC_INFO_LATENCY_SEND_LEN 16
//#define UART_MINI_PC_INFO_NAV_SEND_LEN 11


#define UART_RX_BUF_LENGHT     128
#define UART_MINIPC_FIFO_BUF_LENGTH 512
#define UART_PROTOCOL_FRAME_MAX_SIZE      128

#define UART_TX_BUF_LENGHT     256


//#define NAV_HEADER_SOF 0xA5
//#define NAV_HEADER_EOF 0x44

#define AIM_SEND_HEADER_SOF 0xAA//0x53
#define AIM_SEND_HEADER_EOF 0xBB//0x45

#define LATENCY_HEADER_SOF 0xAC
#define LATENCY_HEADER_EOF 0xCA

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

/* 视觉 → 电控：自瞄目标帧，16 字节（与视觉 2026-07-17 协议一致）
   偏移: 0=0x43 1=aim_ready 2=fire_ready 3..4=yaw(0.01°) 5..6=pitch(0.01°)
         7..8=x(像素) 9..10=y(像素) 11..14=tx_timestamp_ms 15=0xFF */
typedef struct __attribute__((packed))
{
  uint8_t  sof;              //0x43
  uint8_t  aim_ready;
  uint8_t  fire_ready;
  int16_t  aim_yaw;          // 0.01°/LSB，有符号小端
  int16_t  aim_pitch;        // 0.01°/LSB，有符号小端
  uint16_t aim_x;            // 装甲板中心 X（像素）
  uint16_t aim_y;            // 装甲板中心 Y（像素）
  uint32_t tx_timestamp_ms;  // 视觉发送时间戳（墙钟毫秒，32 位）
  uint8_t  eof;              //0xFF
}data_miniPC_aim_t;          // 共 16 字节

//typedef struct __attribute__((packed))
//{
//  uint8_t sof;
//  int16_t x_speed;
//  int16_t y_speed;
//  uint16_t z_angle;
//  uint8_t eof;
//}data_miniPC_nav_t;

/* 电控 → 视觉：云台角度反馈帧 0xAA，8 字节
   yaw/pitch 用 uint16 线性映射 [-180°,180°] -> 0~65535
   视觉用它估角速度做 EC 超前（建议 ≥50Hz） */
typedef struct __attribute__((packed))
{
  uint8_t  sof;       //0xAA
  uint8_t  mode;
  uint16_t yaw;       // uint16 线性映射
  uint16_t pitch;
  uint8_t  shoot;
  uint8_t  eof;       //0xBB
}data_miniPC_aim_send_t;   // 共 8 字节

/* 电控 → 视觉：时延回传帧 0xAC，16 字节
   bytes[2..5] 必须原样回传最近一帧视觉 TX 的 tx_timestamp_ms，否则视觉 latency 乱跳 */
typedef struct __attribute__((packed))
{
  uint8_t  sof;              //0xAC
  uint8_t  version;          //0x01，必须匹配否则视觉丢弃
  uint32_t tx_timestamp_ms;  // 原样 echo 视觉 TX 时间戳
  int16_t  qx;               // 四元数占位（本阶段可填 0）
  int16_t  qy;
  int16_t  qz;
  int16_t  qw;
  uint8_t  flags;            // bit0=四元数有效（本阶段可 0）
  uint8_t  eof;              //0xCA
}data_miniPC_latency_t;      // 共 16 字节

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
void uart_miniPC_aim_unpack_data(int n, uint16_t received_length);
void uart_miniPC_aim_read_data(uint8_t *byte);
void uart_miniPC_aim_send_data(void);
void uart_miniPC_send_frames(void);
uint32_t uart_miniPC_v3_now_us(void);
bool uart_miniPC_v3_command_snapshot(v3_command_snapshot_t *out);
bool uart_miniPC_v3_epoch_mismatch(void);
bool uart_miniPC_v3_local_rezero(
  v3_aim_world_t *world, v3_aim_control_t *controller,
  const v3_sensor_snapshot_t *sensor, v3_reference_input_t *hold_reference);
void uart_miniPC_v3_process_rx(void);
uint16_t uart_miniPC_v3_crc_error_count(void);
uint16_t uart_miniPC_v3_drop_count(void);
uint32_t uart_miniPC_v3_telemetry_skipped(void);
void uart_miniPC_v3_send_scheduled(
  uint32_t tick,
  const gimbal_v3_state_t *state,
  uint32_t state_sample_time_us,
  const gimbal_v3_telemetry_t *telemetry);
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

#ifdef __cplusplus
}
#endif

#endif
