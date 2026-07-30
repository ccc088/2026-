/**
 * @file Track.h
 * @brief 六路循迹模块 —— 线位置检测与误差计算
 *
 * 硬件: 8 路红外对管串口模块（UART1），使用中间 6 路（State bit1~bit6）。
 *       串口 State 返回值中 1=检测到黑线；bit0、bit7 不参与循迹。
 *
 * 实车验证后的物理排线从左到右:
 *   Track6  Track5  Track4  Track3  Track2  Track1
 *     ↑                                        ↑
 *   最左                                     最右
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
 * telemetry 的 raw 值确认“黑线对应 bit=1”。当前串口模块的 State
 * bit1~bit6 已按物理左到右排列，因此不能套用旧 GPIO 排线的镜像。
 * 若实测单个探头左右顺序相反，只修改
 * TRACK_SENSOR_ORDER_REVERSED；不要同时在 PID 中再反转符号。
 */
#define TRACK_SENSOR_ACTIVE_HIGH   0U
#define TRACK_SENSOR_ORDER_REVERSED 0U

/* ---- 函数声明 ---- */

/** @brief 读取 MCU GPIO 实际高低电平，不做黑白逻辑转换。 */
uint8_t track_get_raw_gpio(void);
/** @brief 初始化串口循迹模块并设置为手动查询模式。 */
void track_uart_init(void);
/** @brief 接收 UART1 已到达的状态字节，更新最近一次六路位图。 */
void track_uart_service(void);
/** @brief 向串口循迹模块请求一次状态字节；不阻塞等待返回。 */
void track_uart_request_state(void);
/** @brief 获取模块回传的原始状态字节，未做黑白或左右转换。 */
uint8_t track_uart_get_wire_raw(void);
/** @brief 获取 UART1 自上电以来收到的状态字节总数。 */
uint16_t track_uart_get_rx_count(void);
/** @brief 获取 UART1 已成功发出的状态查询总数。 */
uint16_t track_uart_get_request_count(void);
/** @brief 判断上电后是否至少收到过一次模块状态字节。 */
uint8_t track_uart_has_data(void);

/** @brief 读取最近一次串口逻辑循迹值 (bit0=物理最左，bit5=物理最右，1=黑线) */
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
