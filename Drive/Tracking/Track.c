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

/* ---- 读取单路传感器 ---- */
static inline uint8_t track_read(uint32_t pin)
{
    return (DL_GPIO_readPins(TRACK_PORT, pin) != 0) ? 1 : 0;
}

/* ================================================================
 *  公开接口
 * ================================================================ */

/**
 * @brief 读取 6 路原始值
 * @return bit[0..5] = Track1..Track6, 1=检测到线
 */
uint8_t track_get_raw(void)
{
    uint8_t raw = 0;
    if (track_read(TRACK_PIN_1)) raw |= 0x01;
    if (track_read(TRACK_PIN_2)) raw |= 0x02;
    if (track_read(TRACK_PIN_3)) raw |= 0x04;
    if (track_read(TRACK_PIN_4)) raw |= 0x08;
    if (track_read(TRACK_PIN_5)) raw |= 0x10;
    if (track_read(TRACK_PIN_6)) raw |= 0x20;
    return raw;
}

/**
 * @brief 加权平均位置 (仅在检测到线时更新)
 */
int16_t track_get_position(void)
{
    int32_t sum_weighted = 0;
    int32_t sum_count    = 0;

    for (int i = 0; i < 6; i++)
    {
        uint32_t pin;
        switch (i) {
            case 0: pin = TRACK_PIN_1; break;
            case 1: pin = TRACK_PIN_2; break;
            case 2: pin = TRACK_PIN_3; break;
            case 3: pin = TRACK_PIN_4; break;
            case 4: pin = TRACK_PIN_5; break;
            case 5: pin = TRACK_PIN_6; break;
            default: continue;
        }

        if (DL_GPIO_readPins(TRACK_PORT, pin) != 0)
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
