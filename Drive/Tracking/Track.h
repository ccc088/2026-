/**
 * @file Track.h
 * @brief 六路循迹模块 —— 线位置检测与误差计算
 *
 * 硬件: 6 路红外对管 (GPIOB.18/19/20/24/8/9)
 *       黑线 → 输出高电平; 白底 → 输出低电平
 *
 * 当前车的物理排线从左到右:
 *   Track6  Track5  Track4  Track3  Track2  Track1
 *     ↑                                        ↑
 *   最左                                     最右
 *
 * track_get_raw() 会转换为逻辑左到右顺序。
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

/*
 * 这两个宏描述“车上的实际接线”，而不是控制算法。
 *
 * 使用方法：车静止时，把单个探头分别放在白底和黑线下，通过蓝牙
 * telemetry 的 raw 值确认“黑线对应 bit=1”。若相反，将
 * TRACK_SENSOR_ACTIVE_HIGH 改为 0；若左右转向与实际相反，将
 * TRACK_SENSOR_ORDER_REVERSED 在 0/1 间切换。不要同时在 PID 中再
 * 反转符号，否则会掩盖接线问题。
 */
#define TRACK_SENSOR_ACTIVE_HIGH   1U
#define TRACK_SENSOR_ORDER_REVERSED 1U

/* ---- 函数声明 ---- */

/** @brief 读取逻辑循迹值 (bit0=物理最左，bit5=物理最右，1=黑线) */
uint8_t track_get_raw_gpio(void);
uint8_t track_get_raw(void);

/** @brief 计算线的加权平均位置 (-2500 ~ +2500, 0=居中) */
int16_t track_get_position_from_raw(uint8_t raw);
int16_t track_get_position(void);
void track_reset_position(void);

/** @brief 检查是否完全丢线 (六路全白) */
uint8_t track_is_lost(void);

/** @brief 检查是否在十字路口 (六路全黑) */
uint8_t track_is_cross(void);

#endif
