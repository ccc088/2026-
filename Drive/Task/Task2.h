/**
 * @file Task2.h
 * @brief 2026 H 题第二题：单圈循迹、A 点停车与计时状态机。
 *
 * 本模块不计算循迹 PID，也不直接控制电机；只根据已有的六路 raw、
 * 编码器累计脉冲和系统时钟决定何时完成一圈、何时请求停车。
 */
#ifndef DRIVE_TASK_TASK2_H_
#define DRIVE_TASK_TASK2_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TASK2_IDLE = 0,          /* 未启动。 */
    TASK2_LEAVE_START_LINE,  /* 刚起步，等待确认离开 A 点线。 */
    TASK2_TRACKING,          /* 正常循迹并监测再次经过 A 点线。 */
    TASK2_FINISH_ADVANCE,    /* 已识别终点，按标定值执行前进补偿。 */
    TASK2_DONE,              /* 一圈完成，已向主控制层请求停车。 */
    TASK2_ABORTED            /* 中途被停止键终止。 */
} task2_state_t;

void Task2_Init(void);
void Task2_Start(uint32_t start_tick_ms);
void Task2_Abort(void);

/* 每个 10 ms 控制周期调用一次。返回 true 表示已到达停车点。 */
bool Task2_Update(uint8_t raw, int32_t encoder_left, int32_t encoder_right,
                  uint32_t now_tick_ms);

/* 传感器压到启停线后，车还应向前走的平均编码器脉冲数。
 * 该值用于补偿“传感器中心到车体指定测试点”的距离以及刹车滑行量。 */
void Task2_SetFinishAdvancePulses(uint16_t pulses);
uint16_t Task2_GetFinishAdvancePulses(void);

task2_state_t Task2_GetState(void);
bool Task2_IsActive(void);
bool Task2_IsFinished(void);
uint32_t Task2_GetElapsedMs(uint32_t now_tick_ms);
uint32_t Task2_GetFinalTimeMs(void);

#endif /* DRIVE_TASK_TASK2_H_ */
