/**
 * @file Track.h
 * @brief 六路循迹模块 —— 线位置检测与误差计算
 *
 * 硬件: 6 路红外对管 (GPIOB.18/19/20/24/8/9)
 *       黑线 → 输出低电平; 白底 → 输出高电平
 *
 * 传感器布局 (车头从左到右):
 *   Track1  Track2  Track3  Track4  Track5  Track6
 *     ↑                                        ↑
 *   最左                                     最右
 *
 * 位置权重: -2500  -1500  -500  +500  +1500  +2500
 *   (0 = 线在正中间)
 */
#ifndef __TRACK_H__
#define __TRACK_H__

#include "ti_msp_dl_config.h"
#include <stdint.h>

/* ---- 位置范围 ---- */
#define TRACK_POS_MAX    2500   /* 最右 */
#define TRACK_POS_MIN   (-2500) /* 最左 */
#define TRACK_POS_CENTER 0      /* 正中 */

/* ---- 传感器逻辑 ---- */
#define TRACK_ON_LINE    1   /* 读到1 = 检测到黑线 */

/* ---- 函数声明 ---- */

/** @brief 读取6路传感器的原始值 (bit0~bit5 对应 Track1~Track6) */
uint8_t track_get_raw(void);

/** @brief 计算线的加权平均位置 (-2500 ~ +2500, 0=居中) */
int16_t track_get_position(void);

/** @brief 检查是否完全丢线 (六路全白) */
uint8_t track_is_lost(void);

/** @brief 检查是否在十字路口 (六路全黑) */
uint8_t track_is_cross(void);

#endif
