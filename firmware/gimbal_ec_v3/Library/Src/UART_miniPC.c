#include "UART_miniPC.h"

uart_minipc_irq_entry_t uart_miniPC_irq_enter(
    bool idle_pending,
    uart_minipc_irq_time_callback_t capture_time,
    uart_minipc_irq_handler_callback_t generic_handler,
    void *context)
{
    uart_minipc_irq_entry_t entry = {idle_pending, 0u};

    if (idle_pending && capture_time != NULL)
    {
        entry.received_at_us = capture_time(context);
    }
    if (generic_handler != NULL)
    {
        generic_handler(context);
    }
    return entry;
}

v3_uart_feed_result_t v3_uart_feed_stream(
    gimbal_v3_parser_t *parser,
    v3_command_mailbox_t *mailbox,
    const uint8_t *bytes,
    size_t size,
    uint32_t received_at_us,
    bool references_active,
    v3_uart_sync_request_callback_t queue_sync,
    void *queue_context)
{
    v3_uart_feed_result_t result = {0};
    gimbal_v3_frame_t frame;
    size_t index;

    if (parser == NULL || (bytes == NULL && size != 0u))
    {
        return result;
    }

    for (index = 0u; index < size; ++index)
    {
        gimbal_v3_sync_request_t request;

        if (!gimbal_v3_parser_feed_byte(parser, bytes[index], &frame))
        {
            continue;
        }
        result.frames_decoded++;

        if (frame.message_type == GIMBAL_V3_MSG_REFERENCE)
        {
            result.reference_frames++;
            if (references_active && mailbox != NULL &&
                v3_command_mailbox_publish(mailbox, &frame, received_at_us))
            {
                result.references_published++;
            }
        }
        else if (frame.message_type == GIMBAL_V3_MSG_SYNC_REQUEST &&
                 queue_sync != NULL &&
                 gimbal_v3_decode_sync_request(
                     frame.bytes, frame.size, &request))
        {
            queue_sync(&request, received_at_us, queue_context);
            result.sync_requests_queued++;
        }
    }

    return result;
}

void v3_uart_tx_dispatcher_init(v3_uart_tx_dispatcher_t *dispatcher)
{
    const v3_uart_tx_dispatcher_t empty = {0};
    if (dispatcher != NULL)
    {
        *dispatcher = empty;
    }
}

void v3_uart_tx_dispatcher_note_tick(
    v3_uart_tx_dispatcher_t *dispatcher,
    uint32_t tick)
{
    if (dispatcher == NULL)
    {
        return;
    }
    if ((tick % 2u) == 0u)
    {
        if (dispatcher->state_pending)
        {
            dispatcher->state_coalesced_count++;
        }
        dispatcher->state_pending = true;
    }
    if ((tick % 10u) == 5u)
    {
        if (dispatcher->telemetry_pending)
        {
            dispatcher->telemetry_coalesced_count++;
        }
        dispatcher->telemetry_pending = true;
    }
}

v3_uart_tx_kind_t v3_uart_tx_dispatcher_peek(
    const v3_uart_tx_dispatcher_t *dispatcher,
    bool sync_pending)
{
    if (dispatcher == NULL)
    {
        return V3_UART_TX_NONE;
    }
    if (dispatcher->state_pending)
    {
        return V3_UART_TX_STATE;
    }
    if (sync_pending &&
        (!dispatcher->telemetry_pending ||
         dispatcher->sync_streak == 0u))
    {
        return V3_UART_TX_SYNC_RESPONSE;
    }
    if (dispatcher->telemetry_pending)
    {
        return V3_UART_TX_TELEMETRY;
    }
    return sync_pending ?
        V3_UART_TX_SYNC_RESPONSE : V3_UART_TX_NONE;
}

void v3_uart_tx_dispatcher_accept(
    v3_uart_tx_dispatcher_t *dispatcher,
    v3_uart_tx_kind_t accepted)
{
    if (dispatcher == NULL)
    {
        return;
    }
    if (accepted == V3_UART_TX_STATE)
    {
        dispatcher->state_pending = false;
    }
    else if (accepted == V3_UART_TX_SYNC_RESPONSE)
    {
        dispatcher->sync_streak = 1u;
    }
    else if (accepted == V3_UART_TX_TELEMETRY)
    {
        dispatcher->telemetry_pending = false;
        dispatcher->sync_streak = 0u;
    }
}

bool uart_miniPC_legacy_find_aim_frame(
    const uint8_t *bytes,
    size_t size,
    size_t start,
    size_t *offset)
{
    size_t index;
    if (bytes == NULL || offset == NULL ||
        start > size ||
        size < UART_MINI_PC_INFO_AIM_LEN)
    {
        return false;
    }
    for (index = start;
         index + UART_MINI_PC_INFO_AIM_LEN <= size;
         ++index)
    {
        if (bytes[index] == AIM_HEADER_SOF &&
            bytes[index + UART_MINI_PC_INFO_AIM_LEN - 1u] ==
                AIM_HEADER_EOF)
        {
            *offset = index;
            return true;
        }
    }
    return false;
}

#ifndef V3_UART_HOST_TEST

#include "chain_debug.h"
#include "V3McuTime.h"

#define V3_SYNC_QUEUE_CAPACITY 8u
#define V3_RX_CHUNK_QUEUE_CAPACITY 4u

typedef struct
{
    gimbal_v3_sync_request_t request;
    uint32_t received_at_us;
} v3_pending_sync_t;

typedef struct
{
    uint8_t bytes[UART_RX_BUF_LENGHT];
    uint16_t size;
    uint32_t received_at_us;
} v3_rx_chunk_t;

uint8_t usart1_buf[2][UART_RX_BUF_LENGHT];
uint8_t usart1_send_buf[2][UART_TX_BUF_LENGHT];
data_miniPC_aim_t data_miniPC_aim = {0};
data_miniPC_aim_send_t data_miniPC_aim_send = {0};
data_miniPC_latency_t data_miniPC_latency = {0};
uint32_t miniPC_last_rx_ts = 0;   // 最近一帧视觉 TX 时间戳,供 0xAC 原样回传
#if CHAIN_DEBUG_ENABLED
static uint8_t uart_miniPC_tx_buf[
    sizeof(data_miniPC_aim_send_t) + sizeof(data_miniPC_latency_t) + CHAIN_DEBUG_FRAME_SIZE];
#else
static uint8_t uart_miniPC_tx_buf[sizeof(data_miniPC_aim_send_t) + sizeof(data_miniPC_latency_t)];
#endif
static gimbal_v3_parser_t v3_parser;
static v3_command_mailbox_t v3_mailbox;
static volatile uint8_t v3_sync_head;
static volatile uint8_t v3_sync_tail;
static v3_pending_sync_t v3_sync_queue[V3_SYNC_QUEUE_CAPACITY];
static volatile uint8_t v3_rx_chunk_head;
static volatile uint8_t v3_rx_chunk_tail;
static v3_rx_chunk_t v3_rx_chunks[V3_RX_CHUNK_QUEUE_CAPACITY];
static volatile uint16_t v3_rx_queue_overflow_count;
static uint16_t v3_reference_drop_count;
static uint16_t v3_sync_drop_count;
static v3_uart_tx_dispatcher_t v3_tx_dispatcher;
static gimbal_v3_state_t v3_pending_state;
static gimbal_v3_telemetry_t v3_pending_telemetry;
static uint32_t v3_pending_state_sample_time_us;
static volatile bool v3_tx_in_flight;
static uint16_t v3_state_sequence;
static uint16_t v3_telemetry_sequence;
static uint16_t v3_sync_sequence;
static uint8_t v3_tx_buffer[GIMBAL_V3_STATE_FRAME_SIZE];

/* ========== 卡尔曼滤波实例 ========== */
KalmanFilter_t kf_yaw;   // yaw轴卡尔曼滤波器
KalmanFilter_t kf_pitch; // pitch轴卡尔曼滤波器

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;

extern uint8_t usart6_buf[2][UART_RX_BUF_LENGHT];
extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;

uint8_t tx[9] = {0};
//uint8_t nav_mode = 0;
uint8_t aim_mode = 0;

static uint16_t saturate_u16(uint32_t value)
{
    return value > UINT16_MAX ? UINT16_MAX : (uint16_t)value;
}

uint32_t uart_miniPC_v3_now_us(void)
{
    uint32_t tick_before;
    uint32_t tick_after;
    uint32_t reload_value;
    uint32_t current_value;
    uint32_t time_us;
    bool pending_before;
    bool pending_after;

    do
    {
        tick_before = HAL_GetTick();
        reload_value = SysTick->LOAD;
        pending_before = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
        current_value = SysTick->VAL;
        pending_after = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u;
        tick_after = HAL_GetTick();
    }
    while (tick_before != tick_after ||
           v3_mcu_time_sample_needs_retry(
               pending_before, pending_after));

    if (!v3_mcu_time_from_systick(
            tick_after,
            reload_value,
            current_value,
            pending_after,
            &time_us))
    {
        return tick_after * 1000u;
    }
    return time_us;
}

static void queue_v3_sync_request(
    const gimbal_v3_sync_request_t *request,
    uint32_t received_at_us,
    void *context)
{
    const uint8_t head = v3_sync_head;
    const uint8_t next =
        (uint8_t)((head + 1u) % V3_SYNC_QUEUE_CAPACITY);
    (void)context;

    if (next == v3_sync_tail)
    {
        v3_sync_drop_count++;
        return;
    }
    v3_sync_queue[head].request = *request;
    v3_sync_queue[head].received_at_us = received_at_us;
    v3_sync_head = next;
}

bool uart_miniPC_v3_command_snapshot(v3_command_snapshot_t *out)
{
    return v3_command_mailbox_snapshot(&v3_mailbox, out);
}

bool uart_miniPC_v3_epoch_mismatch(void)
{
    return v3_command_mailbox_epoch_mismatch(&v3_mailbox);
}

bool uart_miniPC_v3_local_rezero(
    v3_aim_world_t *world, v3_aim_control_t *controller,
    const v3_sensor_snapshot_t *sensor, v3_reference_input_t *hold_reference)
{
    return v3_epoch_reset_apply(world, controller, &v3_mailbox, sensor, hold_reference);
}

void uart_miniPC_v3_process_rx(void)
{
    while (v3_rx_chunk_tail != v3_rx_chunk_head)
    {
        const uint8_t tail = v3_rx_chunk_tail;
        const v3_uart_feed_result_t result = v3_uart_feed_stream(
            &v3_parser,
            &v3_mailbox,
            v3_rx_chunks[tail].bytes,
            v3_rx_chunks[tail].size,
            v3_rx_chunks[tail].received_at_us,
            AIM_PROTOCOL_V3 != 0,
            queue_v3_sync_request,
            NULL);
        v3_reference_drop_count = (uint16_t)(
            v3_reference_drop_count +
            (uint16_t)(result.reference_frames -
                       result.references_published));
        v3_rx_chunk_tail =
            (uint8_t)((tail + 1u) % V3_RX_CHUNK_QUEUE_CAPACITY);
    }
}

uint16_t uart_miniPC_v3_crc_error_count(void)
{
    return saturate_u16(v3_parser.crc_errors);
}

uint16_t uart_miniPC_v3_drop_count(void)
{
    return (uint16_t)(
        v3_rx_queue_overflow_count +
        v3_reference_drop_count +
        v3_sync_drop_count);
}

uint32_t uart_miniPC_v3_telemetry_skipped(void)
{
    return v3_tx_dispatcher.telemetry_coalesced_count;
}

static void uart_miniPC_v3_pump(void)
{
    const bool sync_pending = v3_sync_tail != v3_sync_head;
    const v3_uart_tx_kind_t selected =
        v3_uart_tx_dispatcher_peek(
            &v3_tx_dispatcher, sync_pending);
    size_t length = 0u;
    HAL_StatusTypeDef status;

    if (v3_tx_in_flight ||
        huart1.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    if (selected == V3_UART_TX_STATE)
    {
        length = gimbal_v3_encode_state(
            v3_tx_buffer,
            sizeof(v3_tx_buffer),
            v3_state_sequence,
            v3_pending_state_sample_time_us,
            &v3_pending_state);
        if (length != 0u)
        {
            status = HAL_UART_Transmit_DMA(
                &huart1, v3_tx_buffer, (uint16_t)length);
            if (status == HAL_OK)
            {
                v3_tx_in_flight = true;
                v3_uart_tx_dispatcher_accept(
                    &v3_tx_dispatcher, selected);
                v3_state_sequence++;
            }
        }
    }
    else if (selected == V3_UART_TX_SYNC_RESPONSE)
    {
        const uint8_t tail = v3_sync_tail;
        gimbal_v3_sync_response_t response;
        const uint32_t t3_ec_send_us = uart_miniPC_v3_now_us();

        response.sync_id = v3_sync_queue[tail].request.sync_id;
        response.t1_vision_us =
            v3_sync_queue[tail].request.t1_vision_us;
        response.t2_ec_receive_us =
            v3_sync_queue[tail].received_at_us;
        response.t3_ec_send_us = t3_ec_send_us;
        length = gimbal_v3_encode_sync_response(
            v3_tx_buffer,
            sizeof(v3_tx_buffer),
            v3_sync_sequence,
            t3_ec_send_us,
            &response);
        if (length != 0u)
        {
            status = HAL_UART_Transmit_DMA(
                &huart1, v3_tx_buffer, (uint16_t)length);
            if (status == HAL_OK)
            {
                v3_tx_in_flight = true;
                v3_uart_tx_dispatcher_accept(
                    &v3_tx_dispatcher, selected);
                v3_sync_sequence++;
                v3_sync_tail =
                    (uint8_t)((tail + 1u) % V3_SYNC_QUEUE_CAPACITY);
            }
        }
    }
    else if (selected == V3_UART_TX_TELEMETRY)
    {
        const uint32_t sender_time_us = uart_miniPC_v3_now_us();
        length = gimbal_v3_encode_telemetry(
            v3_tx_buffer,
            sizeof(v3_tx_buffer),
            v3_telemetry_sequence,
            sender_time_us,
            &v3_pending_telemetry);
        if (length != 0u)
        {
            status = HAL_UART_Transmit_DMA(
                &huart1, v3_tx_buffer, (uint16_t)length);
            if (status == HAL_OK)
            {
                v3_tx_in_flight = true;
                v3_uart_tx_dispatcher_accept(
                    &v3_tx_dispatcher, selected);
                v3_telemetry_sequence++;
            }
        }
    }
}

void uart_miniPC_v3_send_scheduled(
    uint32_t tick,
    const gimbal_v3_state_t *state,
    uint32_t state_sample_time_us,
    const gimbal_v3_telemetry_t *telemetry)
{
    if (state == NULL || telemetry == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    if ((tick % 2u) == 0u)
    {
        v3_pending_state = *state;
        v3_pending_state_sample_time_us =
            state_sample_time_us;
    }
    if ((tick % 10u) == 5u)
    {
        v3_pending_telemetry = *telemetry;
    }
    v3_uart_tx_dispatcher_note_tick(&v3_tx_dispatcher, tick);
    taskEXIT_CRITICAL();
    uart_miniPC_v3_pump();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
#if AIM_PROTOCOL_V3
    if (huart == &huart1)
    {
        v3_tx_in_flight = false;
        uart_miniPC_v3_pump();
    }
#else
    (void)huart;
#endif
}

void miniPC_aim_Init(void)
{
#if AIM_PROTOCOL_V3
    gimbal_v3_parser_init(&v3_parser);
    v3_command_mailbox_init(&v3_mailbox, 1u);
    v3_sync_head = 0u;
    v3_sync_tail = 0u;
    v3_rx_chunk_head = 0u;
    v3_rx_chunk_tail = 0u;
    v3_rx_queue_overflow_count = 0u;
    v3_reference_drop_count = 0u;
    v3_sync_drop_count = 0u;
    v3_uart_tx_dispatcher_init(&v3_tx_dispatcher);
    v3_tx_in_flight = false;
    v3_state_sequence = 0u;
    v3_telemetry_sequence = 0u;
    v3_sync_sequence = 0u;
#endif
    uart_miniPC_aim_Init(usart1_buf[0], usart1_buf[1], UART_RX_BUF_LENGHT);

#if !AIM_PROTOCOL_V3
    // 防止未初始化直接Update导致 0/0->NaN，进而让aim_yaw/aim_pitch变成0（表现为“检测到目标就停住”）
    Kalman_Init(&kf_yaw, KALMAN_Q_DEFAULT, KALMAN_R_DEFAULT, 0.0f);
    Kalman_Init(&kf_pitch, KALMAN_Q_DEFAULT, KALMAN_R_DEFAULT, 0.0f);
#endif
    // uart_miniPC_send_Init(usart1_send_buf[0], usart1_send_buf[1], UART_TX_BUF_LENGHT);
    //fifo_s_init(&uart_miniPC_fifo, uart_miniPC_fifo_buf, UART_MINIPC_FIFO_BUF_LENGTH);
}

void uart_miniPC_aim_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    // enable the DMA transfer for the receiver and tramsmit request
    // 使能DMA串口接收和发送
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);
    // enalbe idle interrupt
    // 使能空闲中断
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); // 开启中断
    // disable DMA
    // 失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_rx);

    while (hdma_usart1_rx.Instance->CR & DMA_SxCR_EN) // 使能双缓冲区
    {
        __HAL_DMA_DISABLE(&hdma_usart1_rx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

    hdma_usart1_rx.Instance->PAR = (uint32_t)&(USART1->DR);
    // memory buffer 1
    // 内存缓冲区1
    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf); // 设备初始缓冲区，数据存到指定内存区域，地址换为32位指针
    // memory buffer 2
    // 内存缓冲区2
    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf); // 设备备用缓冲区
    // data length
    // 数据长度
    __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, dma_buf_num);

    // enable double memory buffer
    // 使能双缓冲区
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM); // 启用双缓冲模式

    // enable DMA
    // 使能DMA
    __HAL_DMA_ENABLE(&hdma_usart1_rx);

    // disable DMA
    // 失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_tx);

    while (hdma_usart1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart1_tx);
    }

    hdma_usart1_tx.Instance->PAR = (uint32_t)&(USART1->DR); // DR数据寄存器，外设地址
}

//void uart_miniPC_nav_read_data(uint8_t *frame)
//{
//    memcpy(&data_miniPC_nav, frame, sizeof(data_miniPC_nav_t));
//}

void uart_miniPC_aim_read_data(uint8_t *frame)
{
    memcpy(&data_miniPC_aim, frame, sizeof(data_miniPC_aim_t));

    while (data_miniPC_aim.aim_yaw > 18000)
    {
        data_miniPC_aim.aim_yaw -= 36000;
    }
    while (data_miniPC_aim.aim_yaw < -18000)
    {
        data_miniPC_aim.aim_yaw += 36000;
    }

    while (data_miniPC_aim.aim_pitch > 18000)
    {
        data_miniPC_aim.aim_pitch -= 36000;
    }
    while (data_miniPC_aim.aim_pitch < -18000)
    {
        data_miniPC_aim.aim_pitch += 36000;
    }

    // 保存视觉发送时间戳,供 0xAC 时延回传帧原样 echo
    miniPC_last_rx_ts = data_miniPC_aim.tx_timestamp_ms;
    chain_debug_note_aim_rx(
        data_miniPC_aim.tx_timestamp_ms,
        data_miniPC_aim.aim_yaw,
        data_miniPC_aim.aim_pitch,
        data_miniPC_aim.aim_ready,
        data_miniPC_aim.fire_ready);

    // 目标从“未检测”->“检测到”时，用当前测量值重置滤波器，避免第一次锁定因为历史状态导致输出异常/滞后
    //if (data_miniPC_aim.aim_ready == 1 && last_aim_ready == 0)
    //{
    //    Kalman_Init(&kf_yaw, kf_yaw.Q, kf_yaw.R, (float)data_miniPC_aim.aim_yaw);
    //    Kalman_Init(&kf_pitch, kf_pitch.Q, kf_pitch.R, (float)data_miniPC_aim.aim_pitch);
    //}
//
    //float filtered_yaw = (data_miniPC_aim.aim_ready == 1) ? Kalman_Update(&kf_yaw, (float)data_miniPC_aim.aim_yaw)
    //                                                      : (float)data_miniPC_aim.aim_yaw;
    //float filtered_pitch = (data_miniPC_aim.aim_ready == 1) ? Kalman_Update(&kf_pitch, (float)data_miniPC_aim.aim_pitch)
    //                                                        : (float)data_miniPC_aim.aim_pitch;
//
    //data_miniPC_aim.aim_yaw = (int16_t)filtered_yaw;
    //data_miniPC_aim.aim_pitch = (int16_t)filtered_pitch;
//
    //last_aim_ready = data_miniPC_aim.aim_ready;
}

void uart_miniPC_aim_unpack_data(
    int n,
    uint16_t received_length)
{
    size_t offset;
    size_t start = 0u;
    const size_t size =
        received_length <= UART_RX_BUF_LENGHT ?
        received_length : UART_RX_BUF_LENGHT;

    while (uart_miniPC_legacy_find_aim_frame(
               usart1_buf[n], size, start, &offset))
    {
        uart_miniPC_aim_read_data(&usart1_buf[n][offset]);
        aim_mode = 1;
        start = offset + UART_MINI_PC_INFO_AIM_LEN;
    }
}

void uart_miniPC_aim_send_data(void)
{
    // TX 使用独立 DMA，不要用 HAL_UART_GetState()（RX DMA 会导致状态非 READY）。
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        chain_debug_note_uart_tx_busy();
        return;
    }

    // 注意：此处不依赖下行是否收到（周期性回传给 miniPC/视觉）
    (void)HAL_UART_Transmit_DMA(
        &huart1,
        (uint8_t *)&data_miniPC_aim_send,
        (uint16_t)sizeof(data_miniPC_aim_send_t)
    );
}

void uart_miniPC_send_frames(void)
{
    // 把 0xAA 角度反馈帧(8B) + 0xAC 时延回传帧(16B) 拼成 24 字节,一次 DMA 发出
    // 为什么拼一起:MCU 和视觉之间只有一根 TX 线,同一时刻只能发一个 DMA;
    // 分两次调用时,第二次会被下面这个 huart1.gState 检查挡掉(上一帧还没发完)而丢掉。
    // 拼成一次发,不丢帧,也不用在任务里做"交替/等待"。
    uint8_t *p = uart_miniPC_tx_buf;
    uint16_t tx_length = (uint16_t)(sizeof(data_miniPC_aim_send_t) + sizeof(data_miniPC_latency_t));
#if CHAIN_DEBUG_ENABLED
    static uint8_t debug_divider = 0U;
#endif

    if (huart1.gState != HAL_UART_STATE_READY)
    {
        chain_debug_note_uart_tx_busy();
        return;
    }

    // 填 0xAC 时延帧内容
    data_miniPC_latency.sof             = LATENCY_HEADER_SOF;
    data_miniPC_latency.version         = 0x01;
    data_miniPC_latency.tx_timestamp_ms = miniPC_last_rx_ts;
    data_miniPC_latency.qx = data_miniPC_latency.qy = data_miniPC_latency.qz = data_miniPC_latency.qw = 0;
    data_miniPC_latency.flags           = 0;
    data_miniPC_latency.eof             = LATENCY_HEADER_EOF;

    // 0xAA 帧在前,0xAC 帧紧随其后;视觉按 SOF 扫帧会自动把这两帧分开
    memcpy(p, &data_miniPC_aim_send, sizeof(data_miniPC_aim_send_t));
    memcpy(p + sizeof(data_miniPC_aim_send_t), &data_miniPC_latency, sizeof(data_miniPC_latency_t));

#if CHAIN_DEBUG_ENABLED
    /* Every second normal feedback emission carries one 56-byte diagnostic frame.
       At 115200 8N1 the combined 80 bytes take about 6.95 ms on wire. */
    debug_divider++;
    if ((debug_divider & 0x01U) == 0U)
    {
        tx_length += chain_debug_build_frame(
            p + sizeof(data_miniPC_aim_send_t) + sizeof(data_miniPC_latency_t),
            CHAIN_DEBUG_FRAME_SIZE);
    }
#endif

    (void)HAL_UART_Transmit_DMA(&huart1, uart_miniPC_tx_buf, tx_length);
}

#if AIM_PROTOCOL_V3
static uint32_t uart_miniPC_capture_irq_time(void *context)
{
    (void)context;
    return uart_miniPC_v3_now_us();
}
#endif

static void uart_miniPC_run_hal_irq(void *context)
{
    HAL_UART_IRQHandler((UART_HandleTypeDef *)context);
}

void USART1_IRQHandler(void)
{
    const bool idle_pending =
        (USART1->SR & UART_FLAG_IDLE) != 0u;
    const uart_minipc_irq_entry_t entry =
        uart_miniPC_irq_enter(
            idle_pending,
#if AIM_PROTOCOL_V3
            uart_miniPC_capture_irq_time,
#else
            NULL,
#endif
            uart_miniPC_run_hal_irq,
            &huart1);

    if (entry.idle_pending)
    {
        uint16_t received_length;
        uint8_t completed_buffer;

        __HAL_UART_CLEAR_PEFLAG(&huart1);
        received_length = (uint16_t)(
            UART_RX_BUF_LENGHT -
            __HAL_DMA_GET_COUNTER(huart1.hdmarx));

        if ((huart1.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET) // 如果是缓冲区0
        {
            completed_buffer = 0u;
            __HAL_DMA_DISABLE(huart1.hdmarx);                                             // 失能dma
            __HAL_DMA_SET_COUNTER(huart1.hdmarx, UART_RX_BUF_LENGHT);                     // 原本存储空间
            huart1.hdmarx->Instance->CR |= DMA_SxCR_CT;                                   // 将缓冲区变成1
            __HAL_DMA_ENABLE(huart1.hdmarx);                                              // 使能dma
#if !AIM_PROTOCOL_V3
            uart_miniPC_aim_unpack_data(
                0, received_length);
#endif
        }

        else // 如果是缓冲区1
        {
            completed_buffer = 1u;
            __HAL_DMA_DISABLE(huart1.hdmarx);                                             // 失能dma
            __HAL_DMA_SET_COUNTER(huart1.hdmarx, UART_RX_BUF_LENGHT);                     // 原本存储空间
            huart1.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);                                // 将缓冲区变成0
            __HAL_DMA_ENABLE(huart1.hdmarx);                                              // 使能dma
#if !AIM_PROTOCOL_V3
            uart_miniPC_aim_unpack_data(
                1, received_length);
#endif
        }

#if AIM_PROTOCOL_V3
        if (received_length > 0u)
        {
            const uint8_t head = v3_rx_chunk_head;
            const uint8_t next =
                (uint8_t)((head + 1u) % V3_RX_CHUNK_QUEUE_CAPACITY);
            if (next != v3_rx_chunk_tail)
            {
                memcpy(
                    v3_rx_chunks[head].bytes,
                    usart1_buf[completed_buffer],
                    received_length);
                v3_rx_chunks[head].size = received_length;
                v3_rx_chunks[head].received_at_us =
                    entry.received_at_us;
                v3_rx_chunk_head = next;
            }
            else
            {
                v3_rx_queue_overflow_count++;
            }
        }
#else
        (void)completed_buffer;
#endif
    }
}

int float_2_uint(float x, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/* ========== 卡尔曼滤波实例 ========== */
    /**
     * @brief  卡尔曼滤波器初始化
     * @param  kf: 卡尔曼滤波器指针
     * @param  Q: 过程噪声协方差（0.001~0.1，越大跟踪越快但越不平滑）
     * @param  R: 测量噪声协方差（0.1~10，越大越信任预测值）
     * @param  init_val: 初始值
     */
void Kalman_Init(KalmanFilter_t *kf, float Q, float R, float init_val)
{
    // 兜底：避免Q/R被传成0导致后续 0/0
    kf->Q = (Q > 0.0f) ? Q : KALMAN_Q_DEFAULT;
    kf->R = (R > 0.0f) ? R : KALMAN_R_DEFAULT;
    kf->P = 1.0f;      // 初始估计误差协方差
    kf->K = 0.0f;      // 初始卡尔曼增益
    kf->x = init_val;  // 初始状态估计
    kf->inited = 1;
}
    
    /**
     * @brief  卡尔曼滤波更新（每次接收到新测量值时调用）
     * @param  kf: 卡尔曼滤波器指针
     * @param  measurement: 新的测量值（如 aim_yaw 或 aim_pitch）
     * @return 滤波后的最优估计值
     */
float Kalman_Update(KalmanFilter_t *kf, float measurement)
{
    if (kf->inited == 0)
    {
        Kalman_Init(kf, KALMAN_Q_DEFAULT, KALMAN_R_DEFAULT, measurement);
        return kf->x;
    }

    if (kf->Q <= 0.0f)
    {
        kf->Q = KALMAN_Q_DEFAULT;
    }
    if (kf->R <= 0.0f)
    {
        kf->R = KALMAN_R_DEFAULT;
    }

    // 预测步骤：P_predict = P_last + Q
    kf->P = kf->P + kf->Q;

    // 更新步骤
    const float denom = kf->P + kf->R;
    if (denom <= 1e-9f)
    {
        // 极端情况下避免除0：直接跟随测量并重置协方差
        kf->x = measurement;
        kf->P = 1.0f;
        kf->K = 0.0f;
        return kf->x;
    }

    // K = P_predict / (P_predict + R)
    kf->K = kf->P / denom;

    // x_optimal = x_predict + K * (measurement - x_predict)
    kf->x = kf->x + kf->K * (measurement - kf->x);

    // P_optimal = (1 - K) * P_predict
    kf->P = (1.0f - kf->K) * kf->P;

    return kf->x;
}

#endif
