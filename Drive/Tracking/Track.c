/**
 * @file Track.c
 * @brief 六路循迹模块实现
 *
 * 加权平均位置:
 *   position = Σ(w_i × on_line_i) / Σ(on_line_i)
 *   若全部丢线 → 保持上一次有效位置
 */
#include "Drive/Tracking/Track.h"

/* 六路传感器权重 (左负右正) */
static const int16_t track_weight[6] = {
    -2500, -1500, -500,  +500,  +1500,  +2500
};

/* 上一次有效位置 (丢线时保持) */
static int16_t last_position = 0;
/* 串口模块最近返回的一帧六路逻辑值，供 10 ms 控制周期读取。 */
static uint8_t track_uart_raw;
/* 模块 UART 回传的原始字节，不做黑白极性和左右镜像处理。 */
static uint8_t track_uart_wire_raw;
static uint16_t track_uart_rx_count;
static uint16_t track_uart_request_count;
static uint8_t track_uart_has_received;
/* 手动查询模式下一次 0x01 只允许接收一个状态字节。 */
static uint8_t track_uart_waiting_state;
static uint8_t track_uart_wait_ticks;
static uint8_t track_uart_manual_mode_configured;

/* ---- 传感器 GPIO 引脚 ---- */
#define TRACK_PIN_1  GPIO_Tracking_PIN_Track1_PIN
#define TRACK_PIN_2  GPIO_Tracking_PIN_Track2_PIN
#define TRACK_PIN_3  GPIO_Tracking_PIN_Track3_PIN
#define TRACK_PIN_4  GPIO_Tracking_PIN_Track4_PIN
#define TRACK_PIN_5  GPIO_Tracking_PIN_Track5_PIN
#define TRACK_PIN_6  GPIO_Tracking_PIN_Track6_PIN

#define TRACK_PORT   GPIO_Tracking_PORT

/* 串口循迹模块手动模式协议：0x00 设手动模式，0x01 请求 1 字节状态。 */
#define TRACK_UART_CMD_MANUAL_MODE  0x00U
#define TRACK_UART_CMD_READ_STATE   0x01U
/* 八路模块只使用中间六路：State bit1~bit6；两侧 bit0、bit7 不参与循迹。 */
#define TRACK_UART_MIDDLE_SIX_SHIFT 1U

/* The connector is physically mirrored: GPIO Track1 is at the vehicle's
 * right edge and GPIO Track6 is at its left edge. */
#if TRACK_SENSOR_ORDER_REVERSED
static uint8_t track_reverse_bits(uint8_t raw)
{
    uint8_t reversed = 0U;

    if (raw & 0x01U) reversed |= 0x20U;
    if (raw & 0x02U) reversed |= 0x10U;
    if (raw & 0x04U) reversed |= 0x08U;
    if (raw & 0x08U) reversed |= 0x04U;
    if (raw & 0x10U) reversed |= 0x02U;
    if (raw & 0x20U) reversed |= 0x01U;
    return reversed;
}
#endif

static uint8_t track_normalize_uart_raw(uint8_t raw)
{
    /* 串口 State 命令返回的是模块已处理的状态位：1 表示检测到黑线。
     * 它不同于 GPIO 引脚的低有效电平，因此这里不能再次按位取反。 */
    raw = (uint8_t)((raw >> TRACK_UART_MIDDLE_SIX_SHIFT) & 0x3FU);

#if TRACK_SENSOR_ORDER_REVERSED
    raw = track_reverse_bits(raw);
#endif
    return raw;
}

static uint8_t track_uart_send_command(uint8_t command)
{
    if (!DL_UART_Main_isTXFIFOFull(UART_JY901s_INST)) {
        (void)DL_UART_Main_fillTXFIFO(UART_JY901s_INST, &command, 1U);
        return 1U;
    }
    return 0U;
}

/* ================================================================
 *  公开接口
 * ================================================================ */

/**
 * @brief 读取 6 路逻辑循迹值
 * @return bit[0..5] = Track1..Track6, 1=检测到线
 */
uint8_t track_get_raw(void)
{
    return track_uart_raw;
}

/**
 * @brief 读取 MCU GPIO 实际高低电平，不做黑白逻辑转换。
 */
uint8_t track_get_raw_gpio(void)
{
    uint8_t raw = 0U;

    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_1)) raw |= 0x01U;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_2)) raw |= 0x02U;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_3)) raw |= 0x04U;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_4)) raw |= 0x08U;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_5)) raw |= 0x10U;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_6)) raw |= 0x20U;
    return raw;
}

void track_uart_init(void)
{
    /* 丢弃上电前 UART1 FIFO 中可能残留的数据。 */
    while (!DL_UART_Main_isRXFIFOEmpty(UART_JY901s_INST)) {
        (void)DL_UART_Main_receiveData(UART_JY901s_INST);
    }

    track_uart_raw = 0U;
    track_uart_wire_raw = 0U;
    track_uart_rx_count = 0U;
    track_uart_request_count = 0U;
    track_uart_has_received = 0U;
    track_uart_waiting_state = 0U;
    track_uart_wait_ticks = 0U;
    /* 在 SysConfig 初始化完成后的第一个 10 ms 周期再发 0x00，确保
     * 模块已完成上电。手动模式下 0x01 的应答应仅为一个状态字节。 */
    track_uart_manual_mode_configured = 0U;
}

void track_uart_service(void)
{
    /* STM32 参考例程中，手动模式的 0x01 查询只返回一个状态字节。
     * 模块若仍在自动输出或线路有残留字节，不能把每个字节都覆盖成
     * 循迹状态；只采纳发出查询后的首个字节。 */
    while (!DL_UART_Main_isRXFIFOEmpty(UART_JY901s_INST)) {
        uint8_t raw = (uint8_t)DL_UART_Main_receiveData(UART_JY901s_INST);

        if (track_uart_waiting_state) {
            track_uart_wire_raw = raw;
            track_uart_raw = track_normalize_uart_raw(raw);
            track_uart_rx_count++;
            track_uart_has_received = 1U;
            track_uart_waiting_state = 0U;
            track_uart_wait_ticks = 0U;
        }
    }
}

void track_uart_request_state(void)
{
    if (!track_uart_manual_mode_configured) {
        if (track_uart_send_command(TRACK_UART_CMD_MANUAL_MODE)) {
            track_uart_manual_mode_configured = 1U;
        }
        return;
    }

    /* 参考例程会等待本次状态回包完成后再发下一条查询。若回包丢失，
     * 两个控制周期后重试，避免单次通信毛刺让循迹永久停在旧数据。 */
    if (track_uart_waiting_state) {
        if (++track_uart_wait_ticks < 2U) {
            return;
        }
        track_uart_waiting_state = 0U;
        track_uart_wait_ticks = 0U;
    }

    if (track_uart_send_command(TRACK_UART_CMD_READ_STATE)) {
        track_uart_request_count++;
        track_uart_waiting_state = 1U;
    }
}

uint8_t track_uart_get_wire_raw(void)
{
    return track_uart_wire_raw;
}

uint16_t track_uart_get_rx_count(void)
{
    return track_uart_rx_count;
}

uint16_t track_uart_get_request_count(void)
{
    return track_uart_request_count;
}

uint8_t track_uart_has_data(void)
{
    return track_uart_has_received;
}

/**
 * @brief 根据一次已采样的逻辑值计算位置 (仅在检测到线时更新)
 */
int16_t track_get_position_from_raw(uint8_t raw)
{
    int32_t sum_weighted = 0;
    int32_t sum_count    = 0;

    for (int i = 0; i < 6; i++)
    {
        if (raw & (uint8_t)(1U << i))
        {
            sum_weighted += track_weight[i];
            sum_count++;
        }
    }

    if (sum_count > 0)
    {
        last_position = (int16_t)(sum_weighted / sum_count);
    }
    /* 丢线: 保持 last_position 不变 */

    return last_position;
}

/**
 * @brief 加权平均位置 (仅在检测到线时更新)
 */
int16_t track_get_position(void)
{
    return track_get_position_from_raw(track_get_raw());
}

void track_reset_position(void)
{
    last_position = TRACK_POS_CENTER;
}

/**
 * @brief 丢线检测 (六路全白)
 */
uint8_t track_is_lost(void)
{
    return (track_get_raw() == 0x00) ? 1 : 0;
}

/**
 * @brief 十字路口检测 (六路全黑)
 */
uint8_t track_is_cross(void)
{
    return (track_get_raw() == 0x3F) ? 1 : 0;
}
