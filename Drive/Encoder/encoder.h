/**
 * @file    encoder.h
 * @brief   编码器驱动 —— 基于 TIMG 输入捕获的脉冲计数与速度测量
 *
 * 硬件连接 (SysConfig 配置):
 *   编码器1: A相 = PA23 (TIMG7 CCP0, EDGE_TIME 模式)
 *            B相 = PA24 (TIMG7 CCP1, PULSE_WIDTH_UP 模式)
 *   编码器2: A相 = PB6  (TIMG8 CCP0, PULSE_WIDTH_UP 模式)
 *            B相 = PB7  (TIMG8 CCP1, EDGE_TIME 模式)
 *
 * 定时器时钟: BUSCLK = 32 MHz，不分频
 *
 * 包含两层 API:
 *   底层: encoder_init / encoder1_2_get_count / encoder1_2_get_speed
 *   兼容层: hal_encoder_* (桥接旧项目 API → 底层 API)
 */

#ifndef __ENCODER_H__
#define __ENCODER_H__

#include <stdint.h>

/* ============================================================================
 *  类型定义
 * ============================================================================ */

/** @brief 编码器速度结构体（兼容旧项目） */
typedef struct {
    int16_t left;
    int16_t right;
} encoder_speed_t;

/* ============================================================================
 *  底层 API —— 直接操作 DL TimerG 捕获
 * ============================================================================ */

/** @brief 编码器初始化 —— 使能捕获中断、启动定时器计数 */
void encoder_init(void);

/** @brief 获取编码器1累计脉冲数 */
int32_t encoder1_get_count(void);

/** @brief 获取编码器2累计脉冲数 */
int32_t encoder2_get_count(void);

/** @brief Read diagnostic edge counters for physical A/B input pins. */
uint32_t encoder1_get_phase_a_edges(void);
uint32_t encoder1_get_phase_b_edges(void);
uint32_t encoder2_get_phase_a_edges(void);
uint32_t encoder2_get_phase_b_edges(void);

/** @brief 编码器1脉冲计数清零 */
void encoder1_clear(void);

/** @brief 编码器2脉冲计数清零 */
void encoder2_clear(void);

/** @brief 获取编码器1实时速度（脉冲/秒） */
int32_t encoder1_get_speed(void);

/** @brief 获取编码器2实时速度（脉冲/秒） */
int32_t encoder2_get_speed(void);

/* ============================================================================
 *  兼容层 API —— hal_encoder_* (桥接旧项目)
 * ============================================================================ */

/** @brief 初始化编码器（委托 encoder_init） */
void hal_encoder_init(void);

/** @brief 获取带符号方向修正的增量 */
void hal_encoder_get_delta(int16_t *dL, int16_t *dR);

/** @brief 获取原始增量（无方向修正） */
void hal_encoder_get_delta_raw(int16_t *dL, int16_t *dR);

/** @brief 设置方向符号 */
void hal_encoder_set_direction_sign(int8_t left_sign, int8_t right_sign);

/** @brief 采样并返回速度 */
void hal_encoder_get_speed(encoder_speed_t *speed);

/** @brief 采样并缓存速度（300Hz 内环调用） */
void hal_encoder_update_speed_cache(void);

/** @brief 清零编码器计数、增量基准和缓存速度 */
void hal_encoder_reset(void);

/** @brief 读取缓存速度（不消耗增量） */
void hal_encoder_get_speed_cached(encoder_speed_t *speed);

/** @brief 读取累积速度并清零（100Hz 外环调用） */
void hal_encoder_get_speed_accumulated(encoder_speed_t *speed);

#endif /* __ENCODER_H__ */
