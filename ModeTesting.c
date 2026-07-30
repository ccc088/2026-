/*
 * 模块测试 - 循迹小车主控制程序
 * 架构: SysTick 100Hz 标志位驱动
 *
 * 按键:
 *   Key1: 停车
 *   Key2: 启动循迹
 *   Key3: 停车状态下循环切换题目
 *
 * OLED: 左=外环PD 右=实际速度
 */

#include "ModeTesting.h"
#include "Drive/Control/PID.h"
#include "Drive/Control/motor.h"
#include "Drive/Encoder/encoder.h"
#include "Drive/Task/Task2.h"
#include "Drive/Tracking/Track.h"
#include <stdio.h>
#include <string.h>

/* 本题赛道由直线和相切半圆构成，不启用直角/锐角强制转弯状态机。 */
#define SHARP_TURN_STATE_MACHINE_ENABLE 0U

/* 小车运行状态：1 表示允许循迹控制驱动电机。 */
static uint8_t  running    = 0;
/* 当前由 Key3 选择的题目；后续串口屏代码可在此处接入。 */
typedef enum {
    TASK_MODE_2 = 2U,
    TASK_MODE_3,
    TASK_MODE_4,
    TASK_MODE_5,
    TASK_MODE_6
} task_mode_t;
static task_mode_t current_task = TASK_MODE_2;
/* 弯道状态机：0=正常循迹，1=预判锁定，2=强制转弯，3=回线确认。 */
static uint8_t  turn_state = 0;
/* 启动命令后的首个周期跳过速度环更新。 */
static uint8_t  skip_control_once = 0;
/* 当前强制转弯状态已经持续的 10 ms 周期数。 */
static uint8_t  turn_force_ticks = 0;
/* 连续外侧传感器采样数，用于确认预判转弯。 */
static uint8_t  turn_arm_ticks = 0;
/* 当前预判转弯观察已经持续的总 10 ms 周期数。 */
static uint8_t  turn_arm_elapsed_ticks = 0;
/* 预判后连续丢线采样数，用于确认需要转弯。 */
static uint8_t  turn_lost_ticks = 0;
/* 退出强制转弯所需的连续中线采样数。 */
static uint8_t  turn_reacquire_ticks = 0;
/* 重新扫到线后的连续稳定采样数。 */
static uint8_t  turn_recover_ticks = 0;
/* 转弯后屏蔽新的外侧传感器触发的锁定时长。 */
static uint8_t  turn_cooldown_ticks = 0;
/* 循迹传感器启动稳定时长，单位为 10 ms 周期。 */
static uint8_t  turn_startup_ticks = 0;
/* 最近扫到中线的有效窗口；中间传感器扫到线时刷新。 */
static uint8_t  turn_center_recent_ticks = 0;
/* 连续全白采样数，用于保守处理丢线。 */
static uint8_t  line_lost_ticks = 0;
/* 启动后连续扫到中间两路区域的采样数，确认车已稳定在线上。 */
static uint8_t  line_startup_center_ticks = 0;
/* 强制转向命令：+1 为实车左转，-1 为实车右转，0 表示未转弯。 */
static int8_t   turn_dir   = 0;
/* 两轮共用的标称前进基础速度。 */
/* 半径 0.5 m 的连续弯道需要保留左右轮差速余量，避免两侧 PWM 同时饱和。 */
static float    base_speed = 2.0f;
/* 串级控制器的完整运行状态和可调增益。 */
static CascadePID_t pid;
/* 左右轮经过低通滤波后的前进编码器速度。 */
static float    enc_lf = 0.0f, enc_rf = 0.0f;
/* 强制转弯差速占基础速度的比例。 */
static float    turn_delta_ratio = 0.3f;
/* 强制转弯期间使用的基础速度倍率。 */
static float    turn_speed_scale = 0.55f;
/* 经斜坡限制后实际送入速度内环的基础速度。 */
static float    runtime_base_speed = 0.0f;
/* 最小强制转弯时间，单位为 10 ms。120 ms 可避免入弯前旧线
 * 立即取消真正的直角转弯。 */
static uint8_t  turn_min_ticks = 12U;
/* 结束强制转弯前所需的中线采样次数。 */
static uint8_t  turn_center_confirm_ticks = 3U;
/* 强制转弯后的锁定时间，单位为 10 ms 控制周期。 */
static uint8_t  turn_cooldown_limit_ticks = 12U;
/* 保留给电脑端蓝牙配置帧的丢线位置阈值。当前半圆赛道的循迹逻辑
 * 不使用它，因此恢复通信不会重新启用锐角状态机。 */
static int16_t  lost_turn_pos_threshold = 800;
/* 速度反馈低通滤波中最新编码器采样的权重。 */
static float    encoder_filter_alpha = 0.3f;
#define TURN_STARTUP_SETTLE_TICKS 30U
#define TURN_ARM_CONFIRM_TICKS    1U
#define TURN_ARM_TIMEOUT_TICKS    30U
#define TURN_CENTER_RECENT_TICKS  20U
#define TURN_LOST_CONFIRM_TICKS   2U
#define TURN_RECOVER_CONFIRM_TICKS 10U
/* 强制转弯后允许 2.0 s 重新扫到线；超时仍停车，避免真正丢线时
 * 一直单侧转向。控制周期为 10 ms。 */
#define TURN_FORCE_TIMEOUT_TICKS  200U
/* 六路均未扫到黑线时，沿最后有效线位置继续找线的最长时间。
 * 1 tick = 10 ms；半圆弯需要约 1 s 的找线余量，超时才停车。 */
#define LINE_LOST_SEARCH_TICKS   100U
/* 起步后需要连续 200 ms 处于中间两路区域，才允许循迹 PD 参与转向。 */
#define LINE_STARTUP_STABLE_TICKS 20U
/* 丢线找线期间降速，避免保持巡航速度而越过重新出现的黑线。 */
#define LINE_LOST_SPEED_SCALE     0.50f
#define ENCODER_GLITCH_LIMIT      20
#define TURN_DECEL_PER_TICK        0.20f
#define TURN_ACCEL_PER_TICK        0.04f
/* 单帧遥测约 38 字节。UART3 为 9600 bps，20 Hz 可留出命令和确认帧
 * 的带宽，避免发送队列积压；不影响 100 Hz 循迹控制。 */
#define TELEMETRY_PERIOD_TICKS     5U
/* 消抖后的按键状态：当前值、上次值、按下沿和释放沿。 */
unsigned char Key_Val, Key_Old, Key_Down, Key_Up;

static float get_runtime_base_speed(void);

static uint8_t encoder_sample_is_valid(int16_t sample)
{
    return (sample >= -ENCODER_GLITCH_LIMIT)
        && (sample <= ENCODER_GLITCH_LIMIT);
}

static void Key_Scan(void)//按键代码
{
    static uint8_t debounce = 0;
    if (++debounce < 2) {
        Key_Down = 0U;
        Key_Up = 0U;
        return;
    }
    debounce = 0;
    Key_Val  = Key_Read();
    Key_Down = Key_Val & (Key_Old ^ Key_Val);
    Key_Up   = ~Key_Val & (Key_Old ^ Key_Val);
    Key_Old  = Key_Val;
}

static void display_update(void)//oled屏幕显示内容
{
    char buf[24];
    uint32_t elapsed_ms;

    /* 清除旧参数页面残留，只显示当前题目的状态。 */
    OLED_Clear();

    if (current_task == TASK_MODE_2) {
        if (Task2_IsFinished()) {
            elapsed_ms = Task2_GetFinalTimeMs();
            sprintf(buf, "T2:%2lu.%02lus  ",
                    (unsigned long)(elapsed_ms / 1000U),
                    (unsigned long)((elapsed_ms % 1000U) / 10U));
        } else if (Task2_IsActive()) {
            elapsed_ms = Task2_GetElapsedMs((uint32_t)tick_ms);
            sprintf(buf, "T2 RUN %2lu.%02lu",
                    (unsigned long)(elapsed_ms / 1000U),
                    (unsigned long)((elapsed_ms % 1000U) / 10U));
        } else {
            sprintf(buf, "T2: READY      ");
        }
    } else {
        sprintf(buf, "T%u: WAIT     ", (unsigned int)current_task);
    }
    OLED_ShowString(0, 0, (uint8_t*)buf, 8);

    /* 旧的 PID 参数显示暂时关闭，OLED 仅显示题目相关内容。 */
    /*
    sprintf(buf, "O KP:%5.3f     ", pid.line_kp);
    OLED_ShowString(0, 1, (uint8_t*)buf, 8);
    sprintf(buf, "O KD:%5.3f     ", pid.line_kd);
    OLED_ShowString(0, 2, (uint8_t*)buf, 8);
    sprintf(buf, "O LM:%4.1f      ", pid.line_limit);
    OLED_ShowString(0, 3, (uint8_t*)buf, 8);
    sprintf(buf, "I KP:%4.1f      ", pid.inner_kp);
    OLED_ShowString(0, 4, (uint8_t*)buf, 8);
    sprintf(buf, "I KI:%4.1f      ", pid.inner_ki);
    OLED_ShowString(0, 5, (uint8_t*)buf, 8);
    sprintf(buf, "I KD:%4.1f      ", pid.inner_kd);
    OLED_ShowString(0, 6, (uint8_t*)buf, 8);
    sprintf(buf, "I LM:%4.0f      ", pid.inner_limit);
    OLED_ShowString(0, 7, (uint8_t*)buf, 8);
    */
}

/* Key3 只在停车时切换题目；避免比赛运行中误触而改变任务流程。 */
static void task_select_next(void)
{
    if (running) {
        return;
    }

    switch (current_task) {
    case TASK_MODE_2:
        current_task = TASK_MODE_3;
        break;
    case TASK_MODE_3:
        current_task = TASK_MODE_4;
        break;
    case TASK_MODE_4:
        current_task = TASK_MODE_5;
        break;
    case TASK_MODE_5:
        current_task = TASK_MODE_6;
        break;
    case TASK_MODE_6:
    default:
        current_task = TASK_MODE_2;
        break;
    }

    display_update();
}

/* 旧的运行调试信息显示暂时关闭，避免覆盖题目状态。 */
#if 0
static void display_update_runtime_status(void)
{
    static uint8_t column;
    char text[22];
    uint8_t length;

    /* OLED_ShowChar 会执行多次阻塞式 I2C 事务。每次只更新一个字符，
     * 可使每个 10 ms 控制周期耗时受限，同时约 160 ms 刷新完整状态行。 */
    sprintf(text, "RUN:%u S:%u D:%5.2f  ", running, turn_state, pid.delta_speed);
    length = (uint8_t)strlen(text);
    if (column >= length) {
        column = 0U;
    }
    OLED_ShowChar((uint8_t)(column * 6U), 0U, (uint8_t)text[column], 8U);
    column++;
}
#endif

static void control_reset_runtime(void)
{
    turn_state = 0;
    turn_force_ticks = 0;
    turn_arm_ticks = 0;
    turn_arm_elapsed_ticks = 0;
    turn_lost_ticks = 0;
    turn_reacquire_ticks = 0;
    turn_recover_ticks = 0;
    turn_cooldown_ticks = 0;
    turn_startup_ticks = 0;
    turn_center_recent_ticks = 0;
    line_lost_ticks = 0;
    line_startup_center_ticks = 0;
    turn_dir = 0;
    enc_lf = 0.0f;
    enc_rf = 0.0f;
    runtime_base_speed = base_speed;
    track_reset_position();
    hal_encoder_reset();
    PID_Reset(&pid);
}

#if SHARP_TURN_STATE_MACHINE_ENABLE
static float get_turn_delta(void)
{
    float base_abs = (base_speed < 0.0f) ? -base_speed : base_speed;
    float runtime_abs = (runtime_base_speed < 0.0f) ? -runtime_base_speed : runtime_base_speed;
    float delta = base_abs * turn_delta_ratio;

    /* 转弯降速时避免内侧轮反转。 */
    return (delta < runtime_abs) ? delta : runtime_abs;
}
#endif

static float get_target_base_speed(void)
{
    if (turn_state == 2) {
        return base_speed * turn_speed_scale;
    }
    if (line_lost_ticks > 0U) {
        return base_speed * LINE_LOST_SPEED_SCALE;
    }
    return base_speed;
}

static void update_runtime_base_speed(void)
{
    float target = get_target_base_speed();
    float current_abs = (runtime_base_speed < 0.0f) ? -runtime_base_speed : runtime_base_speed;
    float target_abs = (target < 0.0f) ? -target : target;

    if (current_abs > target_abs) {
        current_abs -= TURN_DECEL_PER_TICK;
        if (current_abs < target_abs) current_abs = target_abs;
    } else if (current_abs < target_abs) {
        current_abs += TURN_ACCEL_PER_TICK;
        if (current_abs > target_abs) current_abs = target_abs;
    }
    runtime_base_speed = (target < 0.0f) ? -current_abs : current_abs;
}

static float get_runtime_base_speed(void)
{
    return runtime_base_speed;
}

#if SHARP_TURN_STATE_MACHINE_ENABLE
static void enter_forced_turn(void)
{
    turn_state = 2;
    turn_force_ticks = 0;
    turn_arm_elapsed_ticks = 0;
    turn_lost_ticks = 0;
    turn_reacquire_ticks = 0;
    turn_recover_ticks = 0;
    /* 内侧轮由正常前进循迹切换为零速度目标。只清除其旧速度积分，
     * 避免积分残留在急弯初段继续推动小车直行。 */
    if (turn_dir > 0) {
        pid.inner_integral_left = 0.0f;
    } else {
        pid.inner_integral_right = 0.0f;
    }
    pid.filter_output = 0.0f;
    pid.delta_speed = turn_dir * get_turn_delta();
}

static void cancel_turn_arm(void)
{
    turn_state = 0;
    turn_dir = 0;
    turn_arm_ticks = 0;
    turn_arm_elapsed_ticks = 0;
    turn_lost_ticks = 0;
}
#endif

static void control_start(void)
{
    control_reset_runtime();
    /* 由 update_runtime_base_speed() 从零速逐步加到 base_speed，避免
     * 起步瞬间的左右机械差异先把车推离黑线。 */
    runtime_base_speed = 0.0f;
    if (current_task == TASK_MODE_2) {
        Task2_Start((uint32_t)tick_ms);
    }
    /* 启动前刷新当前题目的提示。 */
    display_update();
    skip_control_once = 1U;
    running = 1U;
}

static void control_stop(void)
{
    running = 0U;
    control_reset_runtime();
    if (current_task == TASK_MODE_2) {
        Task2_Abort();
    }
}

/* 题目正常完成时停车：具体题目的最终数据由各自模块保留。 */
static void control_finish_task(void)
{
    running = 0U;
    control_reset_runtime();
}

/* ========================================================================== */
/* ================ 电脑端蓝牙二进制协议 ================ */
/* ========================================================================== */
/* UART3 用于蓝牙，UART1（原 WIT 接口）专供串口循迹。 */
#if 1
/* 电脑端蓝牙调试助手使用的 HC-05 协议。 */
/* 用于蓝牙遥测的单调递增 10 ms 控制周期计数。 */
static uint32_t control_tick_10ms;
/* MPU6050 数据是否已在本控制周期中更新；当前仅作遥测状态位。 */
static uint8_t imu_valid;
/* 二进制遥测使用的最近一次输入快照。 */
static uint8_t telemetry_raw;
static int16_t telemetry_line_pos;
static int16_t telemetry_line_error;
static int16_t telemetry_encoder_left;
static int16_t telemetry_encoder_right;
static float get_speed_abs(void)
{
    return (base_speed < 0.0f) ? -base_speed : base_speed;
}

static uint16_t payload_u16(const uint8_t *payload)
{
    return (uint16_t)payload[0] | ((uint16_t)payload[1] << 8U);
}

static int16_t payload_i16(const uint8_t *payload)
{
    return (int16_t)payload_u16(payload);
}

static int32_t payload_i32(const uint8_t *payload)
{
    return (int32_t)((uint32_t)payload[0]
                   | ((uint32_t)payload[1] << 8U)
                   | ((uint32_t)payload[2] << 16U)
                   | ((uint32_t)payload[3] << 24U));
}

static serial_config_t serial_get_config(void)
{
    serial_config_t config;

    config.base_speed = base_speed;
    config.line_kp = pid.line_kp;
    config.line_kd = pid.line_kd;
    config.line_limit = pid.line_limit;
    config.turn_delta_ratio = turn_delta_ratio;
    config.turn_speed_scale = turn_speed_scale;
    config.turn_min_ticks = turn_min_ticks;
    config.turn_center_confirm_ticks = turn_center_confirm_ticks;
    config.turn_cooldown_ticks = turn_cooldown_limit_ticks;
    config.lost_turn_pos_threshold = (uint16_t)lost_turn_pos_threshold;
    config.filter_alpha = pid.filter_alpha;
    config.encoder_filter_alpha = encoder_filter_alpha;
    config.speed_kp = pid.inner_kp;
    config.speed_ki = pid.inner_ki;
    config.speed_kd = pid.inner_kd;
    config.speed_limit = pid.inner_limit;
    return config;
}

static uint8_t command_can_update_while_running(void)
{
    return (!running || (turn_state == 0U)) ? 1U : 0U;
}

static void process_serial_command(void)
{
    serial_command_t command;
    serial_result_t result = SERIAL_RESULT_OK;

    if (!serial_take_command(&command)) {
        return;
    }

    switch (command.command) {
    case SERIAL_CMD_PING:
        if (command.length != 0U) result = SERIAL_RESULT_BAD_LENGTH;
        break;

    case SERIAL_CMD_START:
        if (command.length != 0U) result = SERIAL_RESULT_BAD_LENGTH;
        else control_start();
        break;

    case SERIAL_CMD_STOP:
        if (command.length != 0U) result = SERIAL_RESULT_BAD_LENGTH;
        else control_stop();
        break;

    case SERIAL_CMD_GET_CONFIG:
        if (command.length != 0U) result = SERIAL_RESULT_BAD_LENGTH;
        else {
            serial_config_t config = serial_get_config();
            if (!serial_send_config(command.sequence, &config)) {
                result = SERIAL_RESULT_BUSY;
            }
        }
        break;

    case SERIAL_CMD_SET_BASE:
        if (command.length != 2U) {
            result = SERIAL_RESULT_BAD_LENGTH;
        } else if (!command_can_update_while_running()) {
            result = SERIAL_RESULT_UNSAFE;
        } else {
            float value = (float)payload_i16(command.payload) / 100.0f;
            /* 当前小车以正值表示实车前进速度。 */
            if ((value < 0.5f) || (value > 20.0f)) result = SERIAL_RESULT_BAD_RANGE;
            else base_speed = value;
        }
        break;

    case SERIAL_CMD_SET_LINE:
        if (command.length != 10U) {
            result = SERIAL_RESULT_BAD_LENGTH;
        } else if (!command_can_update_while_running()) {
            result = SERIAL_RESULT_UNSAFE;
        } else {
            float kp = (float)payload_i32(&command.payload[0]) / 1000000.0f;
            float kd = (float)payload_i32(&command.payload[4]) / 1000000.0f;
            float limit = (float)payload_i16(&command.payload[8]) / 100.0f;
            if ((kp < 0.0f) || (kp > 0.05f) || (kd < 0.0f) || (kd > 0.05f)
                || (limit < 0.1f) || (limit > get_speed_abs())) {
                result = SERIAL_RESULT_BAD_RANGE;
            } else {
                PID_SetLine_P(&pid, kp, kd, limit);
                pid.line_last_error = 0.0f;
                pid.filter_output = 0.0f;
            }
        }
        break;

    case SERIAL_CMD_SET_TURN_GEOMETRY:
        if (command.length != 4U) {
            result = SERIAL_RESULT_BAD_LENGTH;
        } else if (!command_can_update_while_running()) {
            result = SERIAL_RESULT_UNSAFE;
        } else {
            float ratio = (float)payload_i16(&command.payload[0]) / 1000.0f;
            float scale = (float)payload_i16(&command.payload[2]) / 1000.0f;
            if ((ratio < 0.1f) || (ratio > 1.5f) || (scale < 0.2f) || (scale > 1.0f)) {
                result = SERIAL_RESULT_BAD_RANGE;
            } else {
                turn_delta_ratio = ratio;
                turn_speed_scale = scale;
            }
        }
        break;

    case SERIAL_CMD_SET_TURN_TIMING:
        if (command.length != 8U) {
            result = SERIAL_RESULT_BAD_LENGTH;
        } else if (running) {
            result = SERIAL_RESULT_UNSAFE;
        } else {
            uint16_t min_ticks = payload_u16(&command.payload[0]);
            uint16_t confirm_ticks = payload_u16(&command.payload[2]);
            uint16_t cooldown_ticks = payload_u16(&command.payload[4]);
            uint16_t lost_threshold = payload_u16(&command.payload[6]);
            if ((min_ticks < 1U) || (min_ticks > 50U) || (confirm_ticks < 1U)
                || (confirm_ticks > 20U) || (cooldown_ticks > 100U)
                || (lost_threshold < 100U) || (lost_threshold > 2500U)) {
                result = SERIAL_RESULT_BAD_RANGE;
            } else {
                turn_min_ticks = (uint8_t)min_ticks;
                turn_center_confirm_ticks = (uint8_t)confirm_ticks;
                turn_cooldown_limit_ticks = (uint8_t)cooldown_ticks;
                lost_turn_pos_threshold = (int16_t)lost_threshold;
            }
        }
        break;

    case SERIAL_CMD_SET_FILTER:
        if (command.length != 4U) {
            result = SERIAL_RESULT_BAD_LENGTH;
        } else if (running) {
            result = SERIAL_RESULT_UNSAFE;
        } else {
            float delta_alpha = (float)payload_i16(&command.payload[0]) / 1000.0f;
            float encoder_alpha = (float)payload_i16(&command.payload[2]) / 1000.0f;
            if ((delta_alpha < 0.1f) || (delta_alpha > 0.5f)
                || (encoder_alpha < 0.1f) || (encoder_alpha > 0.8f)) {
                result = SERIAL_RESULT_BAD_RANGE;
            } else {
                PID_SetFilter(&pid, delta_alpha);
                encoder_filter_alpha = encoder_alpha;
                enc_lf = 0.0f;
                enc_rf = 0.0f;
            }
        }
        break;

    case SERIAL_CMD_SET_SPEED_PID:
        if (command.length != 8U) {
            result = SERIAL_RESULT_BAD_LENGTH;
        } else if (running) {
            result = SERIAL_RESULT_UNSAFE;
        } else {
            float kp = (float)payload_i16(&command.payload[0]) / 100.0f;
            float ki = (float)payload_i16(&command.payload[2]) / 100.0f;
            float kd = (float)payload_i16(&command.payload[4]) / 100.0f;
            float limit = (float)payload_i16(&command.payload[6]) / 100.0f;
            if ((kp < 1.0f) || (kp > 100.0f) || (ki < 0.0f) || (ki > 20.0f)
                || (kd < 0.0f) || (kd > 100.0f) || (limit < 50.0f) || (limit > 500.0f)) {
                result = SERIAL_RESULT_BAD_RANGE;
            } else {
                PID_SetSpeed_PID(&pid, kp, ki, kd, limit);
                PID_ResetRuntime(&pid);
            }
        }
        break;

    case SERIAL_CMD_SAVE_PROFILE:
    case SERIAL_CMD_LOAD_PROFILE:
        /* 启用闪存持久化前需要在链接器中预留存储页。 */
        result = SERIAL_RESULT_UNSUPPORTED;
        break;

    default:
        result = SERIAL_RESULT_UNSUPPORTED;
        break;
    }

    serial_send_ack(command.sequence, command.command, result);
}

static void send_telemetry(void)
{
    serial_telemetry_t telemetry;

    /* 蓝牙帧只读取控制周期已保存的快照，不参与任何控制决策。 */
    telemetry.tick_10ms = control_tick_10ms;
    telemetry.running = running;
    telemetry.turn_state = turn_state;
    telemetry.turn_dir = turn_dir;
    telemetry.raw = telemetry_raw;
    telemetry.line_pos = telemetry_line_pos;
    telemetry.base_speed = get_runtime_base_speed();
    telemetry.delta_speed = pid.delta_speed;
    telemetry.left_target = pid.left_target;
    telemetry.right_target = pid.right_target;
    telemetry.encoder_left = telemetry_encoder_left;
    telemetry.encoder_right = telemetry_encoder_right;
    telemetry.pwm_left = pid.left_pwm;
    telemetry.pwm_right = pid.right_pwm;
    telemetry.yaw = 0.0f;
    telemetry.gyro_z = 0;
    telemetry.imu_valid = imu_valid;
    telemetry.uart_wire_raw = track_uart_get_wire_raw();
    telemetry.uart_has_data = track_uart_has_data();
    telemetry.uart_rx_count = track_uart_get_rx_count();
    telemetry.uart_request_count = track_uart_get_request_count();
    telemetry.line_lost_ticks = line_lost_ticks;
    telemetry.selected_task = (uint8_t)current_task;
    telemetry.task_state = (uint8_t)Task2_GetState();
    telemetry.line_error = telemetry_line_error;
    telemetry.line_filter_output = pid.filter_output;
    (void)serial_send_telemetry(&telemetry);
}

static void bluetooth_service_commands(void)
{
    serial_poll();
    process_serial_command();
}

static void bluetooth_capture_telemetry_inputs(uint8_t raw, int16_t line_pos,
                                               const encoder_speed_t *enc)
{
    telemetry_raw = raw;
    telemetry_line_pos = line_pos;
    telemetry_encoder_left = enc->left;
    telemetry_encoder_right = enc->right;
}

static void bluetooth_send_periodic_telemetry(void)
{
    static uint8_t telemetry_ticks;

    if (running && (++telemetry_ticks >= TELEMETRY_PERIOD_TICKS)) {
        telemetry_ticks = 0U;
        send_telemetry();
    } else if (!running) {
        telemetry_ticks = 0U;
    }
}
#endif
/* ========================================================================== */
/* ================= 电脑端蓝牙二进制协议结束 ================= */
/* ========================================================================== */

int main(void)
{
    SYSCFG_DL_init();
    SysTick_Init();
    Motor_Init();//电机初始化
    hal_encoder_init();//编码器初始化
    track_uart_init();
    serial_init();
    Task2_Init();

    OLED_Init();//oled屏幕初始化
    OLED_Clear();//oled屏幕刷新
    MPU6050_Init();

    PID_Init(&pid);//初始化PID控制器
    PID_SetMode(&pid, NAV_MODE_LINE);
    /* 六路模块每相邻一路的位置变化是 500。旧参数 0.006/0.005/4.0
     * 会在一次采样跳变时把差速顶到接近基础速度，直线容易蛇形甚至脱线。
     * 强制转弯仍由 turn_delta_ratio 单独控制，不受这里影响。 */
    /* 单个中间探头对应位置变化 500。保守起步值避免仅偏一格便给出
     * 过大的左右轮差速；外侧探头仍可通过 1.2 的限幅持续纠偏。 */
    PID_SetLine_P(&pid, 0.0010f, 0.0001f, 1.2f);
    /* 新车前进时编码器计数为负，反馈会在进入内环前统一换算为正。
     * 编码器每 10 ms 只有几个脉冲，速度环 D=20 会把量化跳变放大成
     * PWM 正反跳变，因此先禁用速度环微分项。 */
    /* 前馈提供持续驱动力，PID 只做小幅修正，避免低速脉冲式驱动。 */
    PID_SetSpeed_PID(&pid, 10.0f, 0.2f, 0.0f, 300.0f);



    while (1) {
        /* UART1 改由串口循迹模块独占：持续接收上一条状态请求的返回值。 */
        track_uart_service();
        /* 蓝牙模块通过 UART3 收发遥测和控制命令。 */
        serial_service_tx();
        bluetooth_service_commands();
        if (flag_10ms) {
            flag_10ms = 0;
            control_tick_10ms++;
            imu_valid = 0U;

            Key_Scan();
            if (Key_Down == 0x01) {
                control_stop();
            }
            if (Key_Down == 0x02) {
                control_start();
            }
            if (Key_Down == 0x04) {
                task_select_next();
            }

            /* 每 10 ms 向模块发一次状态查询；本周期使用已缓存的上一帧数据，
             * 串口返回会在下一个周期前由 track_uart_service() 收取。 */
            track_uart_request_state();

            /* 无论是否停车都采样这些输入，便于验证传感器电平和手动转动
             * 编码器时的反馈。 */
            {
                /* 当前 10 ms 控制周期内串口返回的六路循迹快照。 */
                uint8_t raw = track_get_raw();
                /* 位置计算、丢线检测和弯道逻辑必须使用同一份传感器快照。
                 * 否则同一周期内两次读取 GPIO 时，移动中的线可能同时被
                 * 误判为存在和丢失。 */
                /* 由原始位图计算出的带符号横向线偏移；0 表示居中。 */
                int16_t line_pos = track_get_position_from_raw(raw);
                /* 相对于 Key2 启动时记录线位置的偏差。 */
                int16_t line_error;
                /* 当前控制周期内测得的原始左右编码器增量。 */
                encoder_speed_t enc;

                hal_encoder_get_speed(&enc);

                /* 只复制本周期快照用于蓝牙发送，不参与循迹计算。 */
                bluetooth_capture_telemetry_inputs(raw, line_pos, &enc);

            /* 当前只有题二的完成条件；其余题目后续实现时再接入。 */
            if ((current_task == TASK_MODE_2) && running
                && Task2_Update(raw, encoder1_get_count(), encoder2_get_count(),
                                (uint32_t)tick_ms)) {
                control_finish_task();
            }

            /* 六路权重关于机械中心对称，位置 0 固定表示车体中心。
             * 启动时不再用首次黑线样本重定义中心，避免将偏离位置固化。 */
            line_error = line_pos;
            telemetry_line_error = line_error;

            if (turn_cooldown_ticks > 0) {
                turn_cooldown_ticks--;
            }
            if (running && (turn_startup_ticks < TURN_STARTUP_SETTLE_TICKS)) {
                turn_startup_ticks++;
            }
            if (running && (line_startup_center_ticks < LINE_STARTUP_STABLE_TICKS)) {
                if ((raw & 0x0CU) != 0U) {
                    line_startup_center_ticks++;
                } else {
                    line_startup_center_ticks = 0U;
                }
            }
            if ((raw != 0x3FU) && ((raw & 0x0CU) != 0U)) {
                turn_center_recent_ticks = TURN_CENTER_RECENT_TICKS;
            } else if (turn_center_recent_ticks > 0U) {
                turn_center_recent_ticks--;
            }

            if (running && skip_control_once) {
                skip_control_once = 0;
            } else if (running) {
                /* ---- 直角/锐角状态机（本题暂时停用，保留供后续题目） ---- */
#if SHARP_TURN_STATE_MACHINE_ENABLE
                switch (turn_state) {
                case 0: /* 正常循迹 */
                    if (raw == 0U) {
                        /* line_pos 在全部丢线时保持最后一次有效位置。继续按
                         * 该方向给差速，才能在弯道越过探头间隙时重新扫到线。
                         * 原代码 30 ms 后清零差速，会让车直走并越离越远。 */
                        if (line_lost_ticks < LINE_LOST_SEARCH_TICKS) {
                            line_lost_ticks++;
                            OuterLoop_Update_Line(&pid, -(float)line_error);
                        } else {
                            /* 最后有效位置也无法找回线，停车而非继续直行。 */
                            control_stop();
                        }
                    } else {
                        turn_lost_ticks = 0U;
                        line_lost_ticks = 0U;
                        OuterLoop_Update_Line(&pid, -(float)line_error);
                    }
                    break;

                case 1: /* 已锁定锐角方向，等待同一方向的丢线 */
                    if (raw == 0U) {
                        if (turn_lost_ticks < TURN_LOST_CONFIRM_TICKS) {
                            turn_lost_ticks++;
                        }
                        if (turn_lost_ticks >= TURN_LOST_CONFIRM_TICKS) {
                            /* turn_dir 来自丢线前的外侧传感器，不再受尖端
                             * 经过后的 last_position 影响。 */
                            enter_forced_turn();
                        }
                    } else {
                        turn_lost_ticks = 0U;
                        turn_arm_elapsed_ticks++;
                        OuterLoop_Update_Line(&pid, -(float)line_error);

                        /* 回到中间或等候太久说明只是普通弯道/误触发，
                         * 取消预判并继续正常循线。 */
                        if ((raw & 0x0CU) != 0U
                            || (turn_arm_elapsed_ticks >= TURN_ARM_TIMEOUT_TICKS)) {
                            cancel_turn_arm();
                        }
                    }
                    break;

                case 2: /* 强制转弯 */
                    pid.delta_speed = turn_dir * get_turn_delta();
                    if (turn_force_ticks < TURN_FORCE_TIMEOUT_TICKS) {
                        turn_force_ticks++;
                    }
                    if (turn_force_ticks >= TURN_FORCE_TIMEOUT_TICKS) {
                        /* 未重新扫到中线说明预判方向错误或真正丢线；安全停车，
                         * 避免持续单侧转向。 */
                        control_stop();
                    } else if ((turn_force_ticks >= turn_min_ticks)
                               && ((raw & 0x0CU) != 0U)) {
                        /* 入弯前的旧直线也可能被外侧探头继续扫到，不能以
                         * 任意非零 raw 退出。至少强转 120 ms，并确认中心
                         * 两路重新扫到线后进入回线确认状态。 */
                        if (++turn_reacquire_ticks >= turn_center_confirm_ticks) {
                            turn_state = 3U;
                            turn_reacquire_ticks = 0U;
                            turn_recover_ticks = 0U;
                            pid.filter_output = 0.0f;
                            pid.delta_speed = 0.0f;
                            OuterLoop_Update_Line(&pid, -(float)line_error);
                        }
                    } else {
                        turn_reacquire_ticks = 0U;
                    }
                    break;

                case 3: /* 已扫到中线，确认新线没有再次丢失 */
                    if (raw == 0U) {
                        /* 中线可能只是从旧线末端短暂扫过。保留原转向方向，
                         * 立刻回到强转，而不是清状态后向错误方向漂走。 */
                        turn_state = 2U;
                        turn_reacquire_ticks = 0U;
                        turn_recover_ticks = 0U;
                        pid.filter_output = 0.0f;
                        pid.delta_speed = turn_dir * get_turn_delta();
                    } else {
                        OuterLoop_Update_Line(&pid, -(float)line_error);
                        if (++turn_recover_ticks >= TURN_RECOVER_CONFIRM_TICKS) {
                            turn_state = 0U;
                            turn_dir = 0;
                            turn_recover_ticks = 0U;
                            turn_cooldown_ticks = turn_cooldown_limit_ticks;
                        }
                    }
                    break;

                /* 防御性默认分支：即使状态变量异常，也不会改变电机方向。 */
                default:
                    cancel_turn_arm();
                    break;
                }
#else
                /* 起步阶段先以低速直走，确认传感器连续处于中间区域后
                 * 才开启 PD，避免二值传感器刚离开双中线就大幅打方向。 */
                turn_state = 0U;
                turn_dir = 0;
                if (line_startup_center_ticks < LINE_STARTUP_STABLE_TICKS) {
                    line_lost_ticks = 0U;
                    pid.delta_speed = 0.0f;
                    pid.filter_output = 0.0f;
                } else if (raw == 0U) {
                    /* 丢线时保留最后有效位置的转向，但 get_target_base_speed()
                     * 会同时把基础速度降为一半；1 秒仍未找回才停车。 */
                    if (line_lost_ticks < LINE_LOST_SEARCH_TICKS) {
                        line_lost_ticks++;
                        OuterLoop_Update_Line(&pid, -(float)line_error);
                    } else {
                        control_stop();
                    }
                } else {
                    line_lost_ticks = 0U;
                    OuterLoop_Update_Line(&pid, -(float)line_error);
                }
#endif
                if (running) {
                /* 不改电机输出方向，也不改编码器底层计数；仅统一速度环
                 * 的物理约定：车实际前进的速度为正。新车的原始编码器
                 * 在前进时为负，所以在这里转换后再参与闭环。 */
                /* 转换左编码器速度，使实车前进为正值。 */
                int16_t left_forward_speed = (int16_t)-enc.left;
                /* 转换右编码器速度，使实车前进为正值。 */
                int16_t right_forward_speed = (int16_t)-enc.right;

                /* 正常地面实测为 0~8 脉冲/10 ms；-141 这类同步跳变是
                 * 编码器干扰，若直接送进内环会把 PWM 误切为 0。无效样本
                 * 只跳过本拍滤波，编码器计数基准仍已正常推进。 */
                if (encoder_sample_is_valid(enc.left)) {
                    enc_lf = encoder_filter_alpha * left_forward_speed
                           + (1.0f - encoder_filter_alpha) * enc_lf;
                }
                if (encoder_sample_is_valid(enc.right)) {
                    enc_rf = encoder_filter_alpha * right_forward_speed
                           + (1.0f - encoder_filter_alpha) * enc_rf;
                }

                update_runtime_base_speed();
#if SHARP_TURN_STATE_MACHINE_ENABLE
                if (turn_state == 2U) {
                    pid.delta_speed = turn_dir * get_turn_delta();
                }
#endif
                InnerLoop_Update(&pid, get_runtime_base_speed(), enc_lf, enc_rf);//设置左右轮pwm
                }
                bluetooth_send_periodic_telemetry();
            }

            }

            if (!running) {
                static uint8_t oled_cnt = 0;
                if (++oled_cnt >= 50U) {
                    oled_cnt = 0;
                    display_update();
                }
            }
         }
    }
}
