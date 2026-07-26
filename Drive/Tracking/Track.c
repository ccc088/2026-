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

/* ---- 传感器引脚宏 (位带操作) ---- */
#define TRACK_PIN_1  GPIO_Tracking_PIN_Track1_PIN
#define TRACK_PIN_2  GPIO_Tracking_PIN_Track2_PIN
#define TRACK_PIN_3  GPIO_Tracking_PIN_Track3_PIN
#define TRACK_PIN_4  GPIO_Tracking_PIN_Track4_PIN
#define TRACK_PIN_5  GPIO_Tracking_PIN_Track5_PIN
#define TRACK_PIN_6  GPIO_Tracking_PIN_Track6_PIN

#define TRACK_PORT   GPIO_Tracking_PORT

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

/* ================================================================
 *  公开接口
 * ================================================================ */

/**
 * @brief 读取 6 路原始值
 * @return bit[0..5] = Track1..Track6, 1=检测到线
 */
uint8_t track_get_raw(void)
{
    uint8_t raw = track_get_raw_gpio();

#if !TRACK_SENSOR_ACTIVE_HIGH
    raw ^= 0x3FU;
#endif
#if TRACK_SENSOR_ORDER_REVERSED
    raw = track_reverse_bits(raw);
#endif
    /* Public raw data is always in vehicle-left-to-right logical order and
     * uses 1 to mean “the line is detected”. */
    return raw;
}

/**
 * @brief 读取 MCU 引脚的实际高低电平，不做黑白逻辑转换
 * @return bit[0..5] = Track1..Track6, 1=引脚高电平(黑线)
 */
uint8_t track_get_raw_gpio(void)
{
    uint8_t raw = 0;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_1)) raw |= 0x01;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_2)) raw |= 0x02;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_3)) raw |= 0x04;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_4)) raw |= 0x08;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_5)) raw |= 0x10;
    if (DL_GPIO_readPins(TRACK_PORT, TRACK_PIN_6)) raw |= 0x20;
    return raw;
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
