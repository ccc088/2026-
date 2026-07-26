/*
 * 模块测试 - 循迹小车主控制程序
 * 架构: SysTick 100Hz 标志位驱动
 *
 * 按键:
 *   Key1: 停车
 *   Key2: 启动循迹
 *
 * OLED: 左=外环PD 右=实际速度
 */

#include "ModeTesting.h"
#include "Drive/Control/PID.h"
#include "Drive/Control/motor.h"
#include "Drive/Encoder/encoder.h"
#include "Drive/Tracking/Track.h"
/* #include "Drive/Serial/serial.h" */  /* 蓝牙/串口通信当前停用 */
#include "Drive/WIT/wit.h"
#include <stdio.h>
#include <string.h>

/* 蓝牙（HC-05/HC-06）、VOFA 串口收发及其参数下发功能已全部停用。
 * 原实现保留在下方 #if 0 块中，方便后续需要时恢复，不参与本次控制。 */

/* 小车运行状态：1 表示允许循迹控制驱动电机。 */
static uint8_t  running    = 0;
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
/* 强制转向命令：+1 为实车左转，-1 为实车右转，0 表示未转弯。 */
static int8_t   turn_dir   = 0;
/* 两轮共用的标称前进基础速度。 */
static float    base_speed = 3.0f;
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
/* 丢线后推断转向方向时使用的线位置绝对值阈值。 */
static int16_t  lost_turn_pos_threshold = 800;
/* Key2 启动且位于线上时记录的传感器位置；用于消除六路阵列中心位于
 * 两个中间探头之间所产生的不可避免的 +/-500 偏置。 */
static int16_t  line_center_offset = 0;
/* Key2 后首次得到有效黑线采样时置为 1。 */
static uint8_t  line_center_calibrated = 0U;
/* 速度反馈低通滤波中最新编码器采样的权重。 */
static float    encoder_filter_alpha = 0.3f;
#if 0 /* 蓝牙二进制遥测缓存：当前停用 */
/* 用于蓝牙遥测的单调递增 10 ms 控制周期计数。 */
static uint32_t control_tick_10ms;
/* 表示当前遥测帧中的 IMU 数据是否有效。 */
static uint8_t  imu_valid;
/* 旧电脑端二进制遥测缓存：手机文本模式下不使用。 */
/* 最新六路循迹传感器位图，保留到发送遥测帧时使用。 */
static uint8_t  telemetry_raw;
/* 最新计算的线位置，保留到发送遥测帧时使用。 */
static int16_t  telemetry_line_pos;
/* 用于二进制遥测的最新未滤波左编码器速度采样。 */
static int16_t  telemetry_encoder_left;
/* 用于二进制遥测的最新未滤波右编码器速度采样。 */
static int16_t  telemetry_encoder_right;
#endif
#define TURN_STARTUP_SETTLE_TICKS 30U
#define TURN_ARM_POS_THRESHOLD    1000
#define TURN_ARM_CONFIRM_TICKS    1U
#define TURN_ARM_TIMEOUT_TICKS    30U
#define TURN_CENTER_RECENT_TICKS  20U
#define TURN_LOST_CONFIRM_TICKS   2U
#define TURN_RECOVER_CONFIRM_TICKS 10U
/* 强制转弯后允许 2.0 s 重新扫到线；超时仍停车，避免真正丢线时
 * 一直单侧转向。控制周期为 10 ms。 */
#define TURN_FORCE_TIMEOUT_TICKS  200U
#define LINE_LOST_HOLD_TICKS       3U
#define ENCODER_GLITCH_LIMIT      20
#define TURN_PRE_SPEED_SCALE       0.75f
#define TURN_RECOVER_SPEED_SCALE   0.65f
#define TURN_DECEL_PER_TICK        0.20f
#define TURN_ACCEL_PER_TICK        0.04f
/* 新车临时安全模式：保持正常循迹，但不让瞬态传感器模式进入弯道状态机。
 * 用于隔离启动左转问题并优先验证速度反馈。 */
#define TURN_DIAGNOSTIC_MODE       0U
#define TELEMETRY_PERIOD_TICKS     1U
/* 手机遥测以 9600 波特率每 500 ms 发送一次完整快照。 */
#define PHONE_TELEMETRY_PERIOD_TICKS 50U
/* 消抖后的按键状态：当前值、上次值、按下沿和释放沿。 */
unsigned char Key_Val, Key_Old, Key_Down, Key_Up;

static float get_runtime_base_speed(void);

static uint8_t encoder_sample_is_valid(int16_t sample)
{
    return (sample >= -ENCODER_GLITCH_LIMIT)
        && (sample <= ENCODER_GLITCH_LIMIT);
}

#if 0 /* 手机蓝牙文本遥测：当前停用 */
/* 手机可读文本遥测：每次更新以三行短文本包含全部实时值和调参参数，
 * 因而不需要物理按键来选择诊断分组。 */
static void phone_send_telemetry(uint8_t raw, int16_t line_pos,
                                 const encoder_speed_t *enc)
{
    static uint8_t print_ticks;

    if (++print_ticks < PHONE_TELEMETRY_PERIOD_TICKS) {
        return;
    }
    print_ticks = 0U;

    serial_printf("tel1,gpio:%u,raw:%u,pos:%d,lost:%u,st:%u,dir:%d,base:%.2f,delta:%.2f,filt:%.2f,tl:%.2f,tr:%.2f\r\n",
                  track_get_raw_gpio(), raw, line_pos, (raw == 0U) ? 1U : 0U,
                  turn_state, turn_dir, get_runtime_base_speed(), pid.delta_speed,
                  pid.filter_output, pid.left_target, pid.right_target);
    serial_printf("tel2,el:%d,er:%d,fl:%.2f,fr:%.2f,cl:%ld,cr:%ld,pl:%d,pr:%d,err:%.2f\r\n",
                  enc->left, enc->right, enc_lf, enc_rf,
                  (long)encoder1_get_count(), (long)encoder2_get_count(),
                  pid.left_pwm, pid.right_pwm, pid.left_target - enc_lf);
    serial_printf("cfg,bset:%.2f,lkp:%.4f,lkd:%.4f,llim:%.2f,skp:%.2f,ski:%.2f,skd:%.2f,slim:%.0f,ratio:%.2f,scale:%.2f,tmin:%u,center:%u,cool:%u,lostp:%d,af:%.2f,aenc:%.2f\r\n",
                  base_speed, pid.line_kp, pid.line_kd, pid.line_limit,
                  pid.inner_kp, pid.inner_ki, pid.inner_kd, pid.inner_limit,
                  turn_delta_ratio, turn_speed_scale, turn_min_ticks,
                  turn_center_confirm_ticks, turn_cooldown_limit_ticks,
                  lost_turn_pos_threshold, pid.filter_alpha, encoder_filter_alpha);
}
#endif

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

    /* 蓝牙/串口统计已停用，保留首行 OLED 区域但不访问 UART。 */
    sprintf(buf, "BT: OFF        ");
    OLED_ShowString(0, 0, (uint8_t*)buf, 8);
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
}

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
    turn_dir = 0;
    enc_lf = 0.0f;
    enc_rf = 0.0f;
    runtime_base_speed = base_speed;
    line_center_offset = 0;
    line_center_calibrated = 0U;
    track_reset_position();
    hal_encoder_reset();
    PID_Reset(&pid);
}

static float get_turn_delta(void)
{
    float base_abs = (base_speed < 0.0f) ? -base_speed : base_speed;
    float runtime_abs = (runtime_base_speed < 0.0f) ? -runtime_base_speed : runtime_base_speed;
    float delta = base_abs * turn_delta_ratio;

    /* 转弯降速时避免内侧轮反转。 */
    return (delta < runtime_abs) ? delta : runtime_abs;
}

static float get_target_base_speed(void)
{
    if (turn_state == 2) {
        return base_speed * turn_speed_scale;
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

#if !TURN_DIAGNOSTIC_MODE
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
    /* 电机使能前允许完整刷新参数界面；运动中只使用
     * display_update_runtime_status() 更新运行状态。 */
    display_update();
    skip_control_once = 1U;
    running = 1U;
}

static void control_stop(void)
{
    running = 0U;
    control_reset_runtime();
}

/* ========================================================================== */
/* ============ 旧电脑端二进制蓝牙协议（当前已禁用） ============ */
/* ========================================================================== */
#if 0 /* 旧电脑端二进制蓝牙协议：当前停用 */
/* 电脑端蓝牙调试助手使用的 HC-05 协议。 */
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
    telemetry.yaw = yaw;
    telemetry.gyro_z = gyro[2];
    telemetry.imu_valid = imu_valid;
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
/* ========== 旧电脑端二进制蓝牙协议结束（当前已禁用） ========== */
/* ========================================================================== */

int main(void)
{
    SYSCFG_DL_init();
    SysTick_Init();
    Motor_Init();//电机初始化
    hal_encoder_init();//编码器初始化

/* ========================================================================== */
/* ===== 旧电脑端二进制协议服务；当前已由预处理条件排除 ===== */
/* ========================================================================== */
    /* serial_init(); -- 蓝牙/串口通信当前停用 */
/* ========================================================================== */
/* ===== 手机文本发送服务停用结束 ===== */
/* ========================================================================== */

    OLED_Init();//oled屏幕初始化
    OLED_Clear();//oled屏幕刷新
    MPU6050_Init();
    // WIT_Init();//维特陀螺仪初始化
    /* serial_printf("\\r\\n=== VOFA FIREWATER READY (UART3 9600) ===\\r\\n");
     * 蓝牙/VOFA 文本输出当前停用。 */

    PID_Init(&pid);//初始化PID控制器
    PID_SetMode(&pid, NAV_MODE_LINE);
    /* 六路模块每相邻一路的位置变化是 500。旧参数 0.006/0.005/4.0
     * 会在一次采样跳变时把差速顶到接近基础速度，直线容易蛇形甚至脱线。
     * 强制转弯仍由 turn_delta_ratio 单独控制，不受这里影响。 */
    /* D 从 0.001 小幅提高到 0.0015：车偏离轨迹时更早加大修正，
     * 回线时则更早减小修正，用于抑制直线左右摆。仍由 2.0 的限幅
     * 限制单次灰度跳变造成的最大差速。 */
    PID_SetLine_P(&pid, 0.0025f, 0.0008f, 1.5f);
    /* 新车前进时编码器计数为负，反馈会在进入内环前统一换算为正。
     * 编码器每 10 ms 只有几个脉冲，速度环 D=20 会把量化跳变放大成
     * PWM 正反跳变，因此先禁用速度环微分项。 */
    /* 前馈提供持续驱动力，PID 只做小幅修正，避免低速脉冲式驱动。 */
    PID_SetSpeed_PID(&pid, 10.0f, 0.2f, 0.0f, 300.0f);



    while (1) {
/* ========================================================================== */
/* ===== 旧二进制遥测和手机文本实时数据均已停用 ===== */
/* ========================================================================== */
        /* bluetooth_service_commands(); / serial_service_tx();
         * 蓝牙/串口收发服务当前停用。 */
/* ========================================================================== */
/* ===== 手机文本实时数据发送停用结束 ===== */
/* ========================================================================== */

        if (flag_10ms) {
            flag_10ms = 0;

            Key_Scan();
            if (Key_Down == 0x01) {
                control_stop();
            }
            if (Key_Down == 0x02) {
                control_start();
            }

            /* 无论是否停车都采样这些输入，便于验证传感器电平和手动转动
             * 编码器时的反馈。 */
            {
                /* 当前 10 ms 控制周期内六路循迹传感器的快照。 */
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

            /* 六路阵列没有正好位于机械中心的探头。黑线起始只压到第 3
             * 或第 4 路时，虽然小车居中，原始位置仍会是 +/-500。首次
             * 记录这个有效起始位置，避免 Key2 后立即产生错误左右修正。 */
            if (running && !line_center_calibrated && (raw != 0U)) {
                line_center_offset = line_pos;
                line_center_calibrated = 1U;
                pid.line_last_error = 0.0f;
                pid.delta_speed = 0.0f;
                pid.filter_output = 0.0f;
            }
            line_error = (int16_t)(line_pos - line_center_offset);

            if (turn_cooldown_ticks > 0) {
                turn_cooldown_ticks--;
            }
            if (running && (turn_startup_ticks < TURN_STARTUP_SETTLE_TICKS)) {
                turn_startup_ticks++;
            }
            if ((raw != 0x3FU) && ((raw & 0x0CU) != 0U)) {
                turn_center_recent_ticks = TURN_CENTER_RECENT_TICKS;
            } else if (turn_center_recent_ticks > 0U) {
                turn_center_recent_ticks--;
            }

            if (running && skip_control_once) {
                skip_control_once = 0;
            } else if (running) {
                /* ---- 直角/锐角状态机 ---- */
#if TURN_DIAGNOSTIC_MODE
                /* 诊断运行：只使用状态 0。丢线时不复用最后线位置盲目转弯。
                 * 黑线越过探头间距时出现一次全白很常见，因此短暂保留上次
                 * 转向命令，而不是立即清零。 */
                turn_state = 0U;
                turn_dir = 0;
                turn_arm_ticks = 0U;
                turn_lost_ticks = 0U;
                turn_reacquire_ticks = 0U;
                turn_recover_ticks = 0U;
                turn_force_ticks = 0U;
                if (raw == 0U) {
                    if (line_lost_ticks < LINE_LOST_HOLD_TICKS) {
                        line_lost_ticks++;
                    }
                    if (line_lost_ticks >= LINE_LOST_HOLD_TICKS) {
                        /* 对持续丢线采用保守处理。不覆盖 filter_output，
                         * 让它在 InnerLoop_Update 中自然衰减，避免转向突变。 */
                        pid.delta_speed = 0.0f;
                    }
                } else {
                    line_lost_ticks = 0U;
                    OuterLoop_Update_Line(&pid, -(float)line_error);
                }
#else
                switch (turn_state) {
                case 0: /* 正常循迹 */
                    if (raw == 0U) {
                        /* 传感器边界处出现一次全白很常见，不能据此盲目原地转。
                         * 必须连续确认丢线，并只使用最后一次有效且明显偏离
                         * 中心的位置来决定方向。 */
                        if (line_lost_ticks < LINE_LOST_HOLD_TICKS) {
                            line_lost_ticks++;
                        }
                        if (turn_lost_ticks < TURN_LOST_CONFIRM_TICKS) {
                            turn_lost_ticks++;
                        }
                        if ((turn_lost_ticks >= TURN_LOST_CONFIRM_TICKS)
                            && (line_error <= -lost_turn_pos_threshold)) {
                            turn_dir = 1;
                            enter_forced_turn();
                        } else if ((turn_lost_ticks >= TURN_LOST_CONFIRM_TICKS)
                                   && (line_error >= lost_turn_pos_threshold)) {
                            turn_dir = -1;
                            enter_forced_turn();
                        } else if (line_lost_ticks >= LINE_LOST_HOLD_TICKS) {
                            /* 持续且居中的丢线无法提供可靠转向方向。让内环
                             * 滤波输出自然衰减，而不是施加突变转向。 */
                            pid.delta_speed = 0.0f;
                        }
                    } else {
                        turn_lost_ticks = 0U;
                        line_lost_ticks = 0U;
                        OuterLoop_Update_Line(&pid, -(float)line_error);

                        /* 锐角方向与正常循迹保持一致：左侧黑线时给右转
                         * 命令，右侧黑线时给左转命令。 */
                        if ((turn_cooldown_ticks == 0U)
                            && (turn_startup_ticks >= TURN_STARTUP_SETTLE_TICKS)
                            && (turn_center_recent_ticks > 0U)
                            && (raw != 0x3FU)) {
                            int8_t candidate_dir = 0;

                            if ((raw & 0x21U) == 0x01U) {
                                candidate_dir = 1;   /* 左外侧 → 右转 */
                            } else if ((raw & 0x21U) == 0x20U) {
                                candidate_dir = -1;  /* 右外侧 → 左转 */
                            }

                            if (candidate_dir != 0) {
                                if (turn_dir == candidate_dir) {
                                    if (turn_arm_ticks < TURN_ARM_CONFIRM_TICKS) {
                                        turn_arm_ticks++;
                                    }
                                } else {
                                    turn_dir = candidate_dir;
                                    turn_arm_ticks = 1U;
                                }
                                if (turn_arm_ticks >= TURN_ARM_CONFIRM_TICKS) {
                                    turn_state = 1U;
                                    turn_arm_elapsed_ticks = 0U;
                                    turn_lost_ticks = 0U;
                                }
                            } else {
                                turn_arm_ticks = 0U;
                                turn_dir = 0;
                            }
                        }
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
                if (turn_state == 2U) {
                    pid.delta_speed = turn_dir * get_turn_delta();
                }
                InnerLoop_Update(&pid, get_runtime_base_speed(), enc_lf, enc_rf);//设置左右轮pwm
                }
            }

/* ========================================================================== */
/* ========================= 蓝牙执行区开始 ================================ */
/* ========================================================================== */
                /* bluetooth_capture_telemetry_inputs();
                 * bluetooth_send_periodic_telemetry();
                 * phone_send_telemetry();
                 * 蓝牙/串口实时数据发送当前停用。 */
/* ========================================================================== */
/* ========================== 蓝牙执行区结束 ================================ */
/* ========================================================================== */
            }

            if (running) {
                display_update_runtime_status();
            } else {
                static uint8_t oled_cnt = 0;
                if (++oled_cnt >= 50U) {
                    oled_cnt = 0;
                    display_update();
                }
            }
         }
    }
}
