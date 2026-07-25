/*
 * ModuleTesting - 循迹小车主控制程序
 * 架构: SysTick 100Hz 标志位驱动
 *
 * 按键:
 *   Key1: 停车
 *   Key2: 启动循迹
 *   Key3: 切换 VOFA 观测数据组
 *
 * OLED: 左=外环PD 右=实际速度
 */

#include "ModeTesting.h"
#include "Drive/Control/PID.h"
#include "Drive/Control/motor.h"
#include "Drive/Encoder/encoder.h"
#include "Drive/Tracking/Track.h"
#include "Drive/Serial/serial.h"
#include "Drive/WIT/wit.h"
#include <stdio.h>
#include <string.h>

/* Communication build switches: enable HC-05 binary command/telemetry and
 * exclude the VOFA text-diagnostic path. */
#define BLUETOOTH_BINARY_PROTOCOL 1U
#define VOFA_DIAGNOSTIC_ENABLE    0U

/* Vehicle run state: 1 while line-following control is allowed to drive motors. */
static uint8_t  running    = 0;
/* Corner state machine: 0=normal following, 1=reserved/armed, 2=forced turn. */
static uint8_t  turn_state = 0;
/* Suppresses one speed-loop update immediately after a start command. */
static uint8_t  skip_control_once = 0;
/* Number of 10 ms periods spent in the current forced-turn state. */
static uint8_t  turn_force_ticks = 0;
/* Consecutive outer-sensor samples confirming a prospective turn. */
static uint8_t  turn_arm_ticks = 0;
/* Total 10 ms duration of the current prospective-turn observation. */
static uint8_t  turn_arm_elapsed_ticks = 0;
/* Consecutive lost-line samples used to confirm a turn after prediction. */
static uint8_t  turn_lost_ticks = 0;
/* Consecutive centre-line samples required to leave a forced turn. */
static uint8_t  turn_reacquire_ticks = 0;
/* Consecutive stable samples after the line has been reacquired. */
static uint8_t  turn_recover_ticks = 0;
/* Post-turn lockout duration that blocks new outer-sensor triggers. */
static uint8_t  turn_cooldown_ticks = 0;
/* Startup settling duration for the line sensors, in 10 ms periods. */
static uint8_t  turn_startup_ticks = 0;
/* Recent-centre-line validity window, refreshed when centre sensors see a line. */
static uint8_t  turn_center_recent_ticks = 0;
/* Consecutive all-white samples; used for conservative line-loss handling. */
static uint8_t  line_lost_ticks = 0;
/* Forced-turn direction: +1 left, -1 right, 0 no active turn. */
static int8_t   turn_dir   = 0;
/* Nominal forward wheel speed used as the base command for both wheels. */
static float    base_speed = 2.0f;
/* Complete cascade-controller runtime state and its tunable gains. */
static CascadePID_t pid;
/* Low-pass-filtered forward encoder speeds for the left and right wheels. */
static float    enc_lf = 0.0f, enc_rf = 0.0f;
/* Forced-turn differential speed as a fraction of the base speed. */
static float    turn_delta_ratio = 0.8f;
/* Base-speed multiplier applied while a forced turn is active. */
static float    turn_speed_scale = 0.5f;
/* Slew-limited base speed actually supplied to the inner speed loop. */
static float    runtime_base_speed = 0.0f;
/* Minimum forced-turn time, expressed in 10 ms control periods. */
static uint8_t  turn_min_ticks = 20U;
/* Number of centre-line samples required before ending a forced turn. */
static uint8_t  turn_center_confirm_ticks = 3U;
/* Lockout time after a forced turn, expressed in 10 ms control periods. */
static uint8_t  turn_cooldown_limit_ticks = 12U;
/* Absolute line-position threshold for inferring direction after a lost line. */
static int16_t  lost_turn_pos_threshold = 800;
/* Weight of the newest encoder sample in the speed feedback low-pass filter. */
static float    encoder_filter_alpha = 0.3f;
/* Monotonic 10 ms control-loop counter used in Bluetooth telemetry. */
static uint32_t control_tick_10ms;
/* Indicates whether the IMU data included in the current telemetry frame is valid. */
static uint8_t  imu_valid;
#if BLUETOOTH_BINARY_PROTOCOL
/* Latest six-channel line-sensor bitmap, retained until the telemetry frame is sent. */
static uint8_t  telemetry_raw;
/* Latest calculated line position, retained until the telemetry frame is sent. */
static int16_t  telemetry_line_pos;
/* Latest unfiltered left encoder speed sample for binary telemetry. */
static int16_t  telemetry_encoder_left;
/* Latest unfiltered right encoder speed sample for binary telemetry. */
static int16_t  telemetry_encoder_right;
#endif
#define TURN_STARTUP_SETTLE_TICKS 30U
#define TURN_ARM_POS_THRESHOLD    1000
#define TURN_ARM_CONFIRM_TICKS    1U
#define TURN_ARM_TIMEOUT_TICKS    30U
#define TURN_CENTER_RECENT_TICKS  20U
#define TURN_LOST_CONFIRM_TICKS   2U
#define TURN_RECOVER_CONFIRM_TICKS 10U
/* 强制转弯后允许 2.0 s 重新扫到中线；超时仍停车，避免真正丢线时
 * 一直单侧转向。控制周期为 10 ms。 */
#define TURN_FORCE_TIMEOUT_TICKS  200U
#define LINE_LOST_HOLD_TICKS       3U
#define ENCODER_GLITCH_LIMIT      20
#define TURN_PRE_SPEED_SCALE       0.75f
#define TURN_RECOVER_SPEED_SCALE   0.65f
#define TURN_DECEL_PER_TICK        0.20f
#define TURN_ACCEL_PER_TICK        0.04f
/* Temporary safety mode for the new vehicle: keep normal line following,
 * but never let a transient sensor pattern enter the corner state machine.
 * This isolates the startup left turn and verifies speed feedback first. */
#define TURN_DIAGNOSTIC_MODE       0U
#define TELEMETRY_PERIOD_TICKS     1U
#define VOFA_PERIOD_TICKS          20U
#define VOFA_GROUP_COUNT           6U
/* Debounced key state: current, previous, falling-edge (press), rising-edge (release). */
unsigned char Key_Val, Key_Old, Key_Down, Key_Up;

static float get_runtime_base_speed(void);

static uint8_t encoder_sample_is_valid(int16_t sample)
{
    return (sample >= -ENCODER_GLITCH_LIMIT)
        && (sample <= ENCODER_GLITCH_LIMIT);
}

#if VOFA_DIAGNOSTIC_ENABLE
/* VOFA+ FireWater text stream. UART_EXTEND currently runs at 9600 baud, so
 * print one compact group at 5 Hz instead of formatting every variable in
 * every 10 ms control tick. Press Key3 to cycle through groups 1..6. */
static uint8_t vofa_group;

static void vofa_send_group(uint8_t raw, int16_t line_pos,
                            const encoder_speed_t *enc)
{
    static uint8_t print_ticks;

    if (++print_ticks < VOFA_PERIOD_TICKS) {
        return;
    }
    print_ticks = 0U;

    switch (vofa_group) {
    case 0: /* Group 1: sensor and line state */
        serial_printf("grp:1,gpio:%u,raw:%u,pos:%d,lost:%u,state:%u,dir:%d\r\n",
                      track_get_raw_gpio(), raw, line_pos, (raw == 0U) ? 1U : 0U,
                      turn_state, turn_dir);
        break;

    case 1: /* Group 2: line outer loop */
        serial_printf("grp:2,base:%.2f,delta:%.2f,df:%.2f,tl:%.2f,tr:%.2f\r\n",
                      get_runtime_base_speed(), pid.delta_speed, pid.filter_output,
                      pid.left_target, pid.right_target);
        break;

    case 2: /* Group 3: raw and filtered encoder feedback */
        serial_printf("grp:3,el:%d,er:%d,fl:%.2f,fr:%.2f,cl:%ld,cr:%ld\r\n",
                      enc->left, enc->right, enc_lf, enc_rf,
                      (long)encoder1_get_count(), (long)encoder2_get_count());
        break;

    case 3: /* Group 4: speed-loop error and PWM */
        serial_printf("grp:4,tl:%.2f,tr:%.2f,fl:%.2f,fr:%.2f,pl:%d,pr:%d,elr:%.2f,err:%.2f\r\n",
                      pid.left_target, pid.right_target, enc_lf, enc_rf,
                      pid.left_pwm, pid.right_pwm,
                      pid.left_target - enc_lf, pid.right_target - enc_rf);
        break;

    case 4: /* Group 5: active line and speed PID parameters */
        serial_printf("grp:5,bset:%.2f,lkp:%.4f,lkd:%.4f,llim:%.2f,skp:%.2f,ski:%.2f,skd:%.2f,slim:%.0f\r\n",
                      base_speed, pid.line_kp, pid.line_kd, pid.line_limit,
                      pid.inner_kp, pid.inner_ki, pid.inner_kd, pid.inner_limit);
        break;

    default: /* Group 6: turn and filter parameters */
        serial_printf("grp:6,ratio:%.2f,scale:%.2f,tmin:%u,center:%u,cool:%u,lostp:%d,af:%.2f,aenc:%.2f\r\n",
                      turn_delta_ratio, turn_speed_scale, turn_min_ticks,
                      turn_center_confirm_ticks, turn_cooldown_limit_ticks,
                      lost_turn_pos_threshold, pid.filter_alpha, encoder_filter_alpha);
        break;
    }
}

static void vofa_next_group(void)
{
    vofa_group++;
    if (vofa_group >= VOFA_GROUP_COUNT) {
        vofa_group = 0U;
    }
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

    sprintf(buf, "B:%5u F:%5u ", serial_get_rx_byte_count(), serial_get_rx_command_count());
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

    /* OLED_ShowChar performs several blocking I2C transactions. Updating one
     * character at a time keeps each 10 ms control period bounded while this
     * dynamic status row is completely refreshed in about 160 ms. */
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
    track_reset_position();
    hal_encoder_reset();
    PID_Reset(&pid);
}

static float get_turn_delta(void)
{
    float base_abs = (base_speed < 0.0f) ? -base_speed : base_speed;
    float runtime_abs = (runtime_base_speed < 0.0f) ? -runtime_base_speed : runtime_base_speed;
    float delta = base_abs * turn_delta_ratio;

    /* Keep the inner wheel from reversing while the turn speed is reduced. */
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
    /* The inside wheel changes from normal forward tracking to a zero-speed
     * target. Discard only its old speed-integral carry-over so it does not
     * keep pushing straight through the first part of a sharp turn. */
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
    /* A full parameter screen is allowed before the motors are enabled.
     * During motion only display_update_runtime_status() is used. */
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
/* ======================= BLUETOOTH PROGRAM BEGIN ========================== */
/* ========================================================================== */
#if BLUETOOTH_BINARY_PROTOCOL
/* HC-05 protocol used by the desktop Bluetooth debug assistant. */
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
            /* The current car uses a positive physical forward speed. */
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
        /* Flash persistence needs a linker-reserved page before it is enabled. */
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
/* ======================== BLUETOOTH PROGRAM END =========================== */
/* ========================================================================== */

int main(void)
{
    SYSCFG_DL_init();
    SysTick_Init();
    Motor_Init();//电机初始化
    hal_encoder_init();//编码器初始化

/* ========================================================================== */
/* ======================= BLUETOOTH EXECUTE BEGIN ========================== */
/* ========================================================================== */
    /* Initializes UART_EXTEND framing, RX parsing and the non-blocking TX queue. */
    serial_init();
/* ========================================================================== */
/* ======================== BLUETOOTH EXECUTE END =========================== */
/* ========================================================================== */

    OLED_Init();//oled屏幕初始化
    OLED_Clear();//oled屏幕刷新
    MPU6050_Init();
    // WIT_Init();//维特陀螺仪初始化
#if VOFA_DIAGNOSTIC_ENABLE
    serial_printf("\r\n=== VOFA FIREWATER READY (UART3 9600) ===\r\n");
#endif

    PID_Init(&pid);//初始化PID控制器
    PID_SetMode(&pid, NAV_MODE_LINE);
    /* 六路模块每相邻一路的位置变化是 500。旧参数 0.006/0.005/4.0
     * 会在一次采样跳变时把差速顶到接近基础速度，直线容易蛇形甚至脱线。
     * 强制转弯仍由 turn_delta_ratio 单独控制，不受这里影响。 */
    /* D 从 0.001 小幅提高到 0.0015：车偏离轨迹时更早加大修正，
     * 回线时则更早减小修正，用于抑制直线左右摆。仍由 2.0 的限幅
     * 限制单次灰度跳变造成的最大差速。 */
    PID_SetLine_P(&pid, 0.003f, 0.0015f, 2.0f);
    /* 新车前进时编码器计数为负，反馈会在进入内环前统一换算为正。
     * 编码器每 10 ms 只有几个脉冲，速度环 D=20 会把量化跳变放大成
     * PWM 正反跳变，因此先禁用速度环微分项。 */
    /* 前馈提供持续驱动力，PID 只做小幅修正，避免低速脉冲式驱动。 */
    PID_SetSpeed_PID(&pid, 10.0f, 0.2f, 0.0f, 300.0f);



    while (1) {
/* ========================================================================== */
/* ======================= BLUETOOTH EXECUTE BEGIN ========================== */
/* ========================================================================== */
#if BLUETOOTH_BINARY_PROTOCOL
        bluetooth_service_commands();
#elif VOFA_DIAGNOSTIC_ENABLE
        serial_service_tx();
#endif
/* ========================================================================== */
/* ======================== BLUETOOTH EXECUTE END =========================== */
/* ========================================================================== */

        if (flag_10ms) {
            flag_10ms = 0;
            control_tick_10ms++;

            Key_Scan();
            if (Key_Down == 0x01) {
                control_stop();
            }
            if (Key_Down == 0x02) {
                control_start();
            }
            if (Key_Down == 0x04) {
#if VOFA_DIAGNOSTIC_ENABLE
                vofa_next_group();
#endif
            }
            /* IMU data is diagnostic only; mark it invalid until this tick
             * obtains and publishes a verified sample. */
            imu_valid = 0U;

            /* Always sample these inputs, including while stopped. This lets
             * the serial log verify sensor levels and hand-turned encoders. */
            {
                /* Snapshot of all six line sensors for this 10 ms control period. */
                uint8_t raw = track_get_raw();
                /* Position, loss detection and corner logic must use the
                 * same sensor snapshot.  Reading GPIO twice can otherwise
                 * make a moving line look both present and lost in one tick. */
                /* Signed lateral line offset derived from raw; 0 represents the centre. */
                int16_t line_pos = track_get_position_from_raw(raw);
                /* Raw left/right encoder increments measured during this control period. */
                encoder_speed_t enc;

                hal_encoder_get_speed(&enc);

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
                /* Diagnostic run: state 0 only. A loss deliberately does not
                 * reuse the last line position to start a blind turn. A
                 * single all-white sample is common while tape crosses the
                 * sensor spacing, so keep the last steering command for a
                 * short grace interval instead of resetting it immediately. */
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
                        /* A sustained loss is handled conservatively. Do not
                         * overwrite filter_output: allowing it to decay in
                         * InnerLoop_Update avoids a sudden steering step. */
                        pid.delta_speed = 0.0f;
                    }
                } else {
                    line_lost_ticks = 0U;
                    OuterLoop_Update_Line(&pid, -(float)line_pos);
                }
#else
                switch (turn_state) {
                case 0: /* 正常循迹 */
                    if (raw == 0U) {
                        /* A single all-white sample is common at a sensor
                         * boundary.  Do not convert it into a blind pivot;
                         * require consecutive loss samples and use only the
                         * last valid, clearly off-centre position for the
                         * direction decision. */
                        if (line_lost_ticks < LINE_LOST_HOLD_TICKS) {
                            line_lost_ticks++;
                        }
                        if (turn_lost_ticks < TURN_LOST_CONFIRM_TICKS) {
                            turn_lost_ticks++;
                        }
                        if ((turn_lost_ticks >= TURN_LOST_CONFIRM_TICKS)
                            && (line_pos <= -lost_turn_pos_threshold)) {
                            turn_dir = 1;
                            enter_forced_turn();
                        } else if ((turn_lost_ticks >= TURN_LOST_CONFIRM_TICKS)
                                   && (line_pos >= lost_turn_pos_threshold)) {
                            turn_dir = -1;
                            enter_forced_turn();
                        } else if (line_lost_ticks >= LINE_LOST_HOLD_TICKS) {
                            /* A sustained, centred loss cannot provide a
                             * safe turn direction. Let the inner-loop filter
                             * decay instead of imposing a steering step. */
                            pid.delta_speed = 0.0f;
                        }
                    } else {
                        turn_lost_ticks = 0U;
                        line_lost_ticks = 0U;
                        OuterLoop_Update_Line(&pid, -(float)line_pos);

                        /* 锐角的方向必须在“线还可见”时确定。过去的实现
                         * 等全白后才用 last_position 猜方向；灰度阵列扫过
                         * 尖端时，最后的加权位置可能已经翻到对侧，导致
                         * 应右转却强制左转。逻辑 raw 的 bit0 是车左外侧、
                         * bit5 是车右外侧；delta 正为左转、负为右转。 */
                        if ((turn_cooldown_ticks == 0U)
                            && (turn_startup_ticks >= TURN_STARTUP_SETTLE_TICKS)
                            && (turn_center_recent_ticks > 0U)
                            && (raw != 0x3FU)) {
                            int8_t candidate_dir = 0;

                            if ((raw & 0x21U) == 0x01U) {
                                candidate_dir = 1;   /* 左外侧 → 左锐角 */
                            } else if ((raw & 0x21U) == 0x20U) {
                                candidate_dir = -1;  /* 右外侧 → 右锐角 */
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
                        OuterLoop_Update_Line(&pid, -(float)line_pos);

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
                        /* No centre-line reacquisition means the predicted
                         * corner direction was wrong or the line was lost.
                         * Stop safely instead of pivoting forever. */
                        control_stop();
                    } else if ((turn_force_ticks >= turn_min_ticks) && (raw & 0x0CU)) {
                        if (++turn_reacquire_ticks >= turn_center_confirm_ticks) {
                            turn_state = 0U;
                            turn_dir = 0;
                            turn_reacquire_ticks = 0U;
                            turn_cooldown_ticks = turn_cooldown_limit_ticks;
                            pid.filter_output = 0.0f;
                        }
                    } else {
                        turn_reacquire_ticks = 0U;
                    }
                    break;

                /* Keep a defensive default in case corrupted state memory is
                 * ever observed; this path cannot change motor direction. */
                default:
                    cancel_turn_arm();
                    break;
                }
#endif

                if (running) {
                /* 不改电机输出方向，也不改编码器底层计数；仅统一速度环
                 * 的物理约定：车实际前进的速度为正。新车的原始编码器
                 * 在前进时为负，所以在这里转换后再参与闭环。 */
                /* Left encoder speed converted so physical forward motion is positive. */
                int16_t left_forward_speed = (int16_t)-enc.left;
                /* Right encoder speed converted so physical forward motion is positive. */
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
/* ======================= BLUETOOTH EXECUTE BEGIN ========================== */
/* ========================================================================== */
#if BLUETOOTH_BINARY_PROTOCOL
                bluetooth_capture_telemetry_inputs(raw, line_pos, &enc);
                bluetooth_send_periodic_telemetry();
#elif VOFA_DIAGNOSTIC_ENABLE
                vofa_send_group(raw, line_pos, &enc);
#endif
/* ========================================================================== */
/* ======================== BLUETOOTH EXECUTE END =========================== */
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
