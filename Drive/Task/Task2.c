/**
 * @file Task2.c
 * @brief H 题第二题任务状态机。
 */
#include "Drive/Task/Task2.h"

/* A 点垂直启停线覆盖六路探头时的逻辑位图。 */
#define TASK2_START_LINE_RAW              0x3FU
/* 连续两次 10 ms 样本确认，避免普通循迹毛刺误触发。 */
#define TASK2_MARKER_CONFIRM_TICKS        2U
/* 启动后连续三拍没有压到启停线，才允许识别返回 A 点。 */
#define TASK2_CLEAR_CONFIRM_TICKS         3U
/* 即使初始摆放未使六路同时压线，也不能在刚起步时误判完成一圈。 */
#define TASK2_MIN_ARM_TIME_MS            800U
/* 首次实车测试先从 0 开始；根据停车偏差再标定。 */
#define TASK2_DEFAULT_FINISH_ADVANCE_PULSES 0U

/* 题二当前运行阶段：起点离线、绕圈、终点补偿或完成。 */
static task2_state_t task2_state;
/* 连续检测到 A 点线的次数，用于过滤单次传感器毛刺。 */
static uint8_t marker_ticks;
/* 启动后连续未检测到 A 点线的次数，用于确认车辆已经离开起点。 */
static uint8_t clear_ticks;
/* 识别到终点线后需要额外前进的平均编码器脉冲数。 */
static uint16_t finish_advance_pulses;
/* 按下启动键时的系统毫秒计数，用于计算本圈用时。 */
static uint32_t start_tick_ms;
/* 完成时锁存的本圈用时，完成后显示值不再变化。 */
static uint32_t final_time_ms;
/* 首次识别到终点线时的平均编码器里程，作为补偿距离的起点。 */
static uint32_t finish_start_distance;

static uint32_t abs_i32_to_u32(int32_t value)
{
    /* 不会对 INT32_MIN 取负：本任务的一圈脉冲数远小于该范围。 */
    return (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
}

static uint32_t encoder_average_distance(int32_t encoder_left,
                                         int32_t encoder_right)
{
    return (abs_i32_to_u32(encoder_left) + abs_i32_to_u32(encoder_right)) / 2U;
}

static bool is_start_line(uint8_t raw)
{
    return (raw & TASK2_START_LINE_RAW) == TASK2_START_LINE_RAW;
}

void Task2_Init(void)
{
    task2_state = TASK2_IDLE;
    marker_ticks = 0U;
    clear_ticks = 0U;
    finish_advance_pulses = TASK2_DEFAULT_FINISH_ADVANCE_PULSES;
    start_tick_ms = 0U;
    final_time_ms = 0U;
    finish_start_distance = 0U;
}

void Task2_Start(uint32_t start_time_ms)
{
    task2_state = TASK2_LEAVE_START_LINE;
    marker_ticks = 0U;
    clear_ticks = 0U;
    start_tick_ms = start_time_ms;
    final_time_ms = 0U;
    finish_start_distance = 0U;
}

void Task2_Abort(void)
{
    if ((task2_state != TASK2_IDLE) && (task2_state != TASK2_DONE)) {
        task2_state = TASK2_ABORTED;
    }
}

bool Task2_Update(uint8_t raw, int32_t encoder_left, int32_t encoder_right,
                  uint32_t now_tick_ms)
{
    switch (task2_state) {
    case TASK2_LEAVE_START_LINE:
        /* 起步时仍可能压在 A 点垂直线，必须先确认完全离开。 */
        if (is_start_line(raw)) {
            clear_ticks = 0U;
        } else if (clear_ticks < TASK2_CLEAR_CONFIRM_TICKS) {
            clear_ticks++;
        }

        /* 三拍离线通常在启动后 30 ms 就满足，但必须继续等待最小运行
         * 时间结束后再解锁终点识别。原先把时间判断放在递增分支内，会
         * 导致 clear_ticks 到达上限后状态永久停在 LEAVE_START_LINE。 */
        if ((clear_ticks >= TASK2_CLEAR_CONFIRM_TICKS)
            && ((now_tick_ms - start_tick_ms) >= TASK2_MIN_ARM_TIME_MS)) {
            task2_state = TASK2_TRACKING;
            marker_ticks = 0U;
        }
        break;

    case TASK2_TRACKING:
        /* 车辆已离开起点，此后重新检测到 A 点横线才可认为完成一圈。 */
        if (is_start_line(raw)) {
            if (marker_ticks < TASK2_MARKER_CONFIRM_TICKS) {
                marker_ticks++;
            }
            if (marker_ticks >= TASK2_MARKER_CONFIRM_TICKS) {
                /* 这是离开 A 点后的下一次有效启停线，即完成一圈。 */
                task2_state = TASK2_FINISH_ADVANCE;
                finish_start_distance =
                    encoder_average_distance(encoder_left, encoder_right);
            }
        } else {
            marker_ticks = 0U;
        }
        break;

    case TASK2_FINISH_ADVANCE:
        /* 终点补偿为 0 时，本次进入该状态后立即请求停车。 */
        if ((encoder_average_distance(encoder_left, encoder_right)
             - finish_start_distance) >= finish_advance_pulses) {
            final_time_ms = now_tick_ms - start_tick_ms;
            task2_state = TASK2_DONE;
            return true;
        }
        break;

    default:
        break;
    }

    return false;
}

void Task2_SetFinishAdvancePulses(uint16_t pulses)
{
    finish_advance_pulses = pulses;
}

uint16_t Task2_GetFinishAdvancePulses(void)
{
    return finish_advance_pulses;
}

task2_state_t Task2_GetState(void)
{
    return task2_state;
}

bool Task2_IsActive(void)
{
    return (task2_state == TASK2_LEAVE_START_LINE)
        || (task2_state == TASK2_TRACKING)
        || (task2_state == TASK2_FINISH_ADVANCE);
}

bool Task2_IsFinished(void)
{
    return task2_state == TASK2_DONE;
}

uint32_t Task2_GetElapsedMs(uint32_t now_tick_ms)
{
    if (task2_state == TASK2_DONE) {
        return final_time_ms;
    }
    if (Task2_IsActive()) {
        return now_tick_ms - start_tick_ms;
    }
    return 0U;
}

uint32_t Task2_GetFinalTimeMs(void)
{
    return final_time_ms;
}
