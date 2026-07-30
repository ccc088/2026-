/**
 * @file serial.h
 * @brief UART3 上的蓝牙二进制遥测与命令传输。
 *
 * Frame: AA 55 | type | sequence | payload length | payload | CRC16-IBM LE.
 * The transport only queues validated frames. Control decisions stay in
 * ModeTesting.c, where commands can be applied at a safe control boundary.
 */
#ifndef DRIVE_SERIAL_SERIAL_H_
#define DRIVE_SERIAL_SERIAL_H_

#include <stdbool.h>
#include <stdint.h>
#include "ti_msp_dl_config.h"

#define SERIAL_PROTOCOL_VERSION        1U
#define SERIAL_MAX_COMMAND_PAYLOAD      20U

typedef enum {
    SERIAL_PACKET_TELEMETRY = 0x01,
    SERIAL_PACKET_COMMAND   = 0x10,
    SERIAL_PACKET_ACK       = 0x11,
    SERIAL_PACKET_CONFIG    = 0x12
} serial_packet_type_t;

typedef enum {
    SERIAL_CMD_PING              = 0x01,
    SERIAL_CMD_START             = 0x02,
    SERIAL_CMD_STOP              = 0x03,
    SERIAL_CMD_GET_CONFIG        = 0x04,
    SERIAL_CMD_SET_BASE          = 0x10,
    SERIAL_CMD_SET_LINE          = 0x11,
    SERIAL_CMD_SET_TURN_GEOMETRY = 0x12,
    SERIAL_CMD_SET_TURN_TIMING   = 0x13,
    SERIAL_CMD_SET_FILTER        = 0x14,
    SERIAL_CMD_SET_SPEED_PID     = 0x15,
    SERIAL_CMD_SAVE_PROFILE      = 0x20,
    SERIAL_CMD_LOAD_PROFILE      = 0x21
} serial_command_id_t;

typedef enum {
    SERIAL_RESULT_OK          = 0,
    SERIAL_RESULT_BAD_LENGTH  = 1,
    SERIAL_RESULT_BAD_RANGE   = 2,
    SERIAL_RESULT_UNSAFE      = 3,
    SERIAL_RESULT_UNSUPPORTED = 4,
    SERIAL_RESULT_BUSY        = 5
} serial_result_t;

typedef struct {
    uint8_t sequence;
    uint8_t command;
    uint8_t length;
    uint8_t payload[SERIAL_MAX_COMMAND_PAYLOAD];
} serial_command_t;

/* All float fields are encoded as signed fixed point in transmitted packets. */
typedef struct {
    uint32_t tick_10ms;
    uint8_t running;
    uint8_t turn_state;
    int8_t turn_dir;
    uint8_t raw;
    int16_t line_pos;
    float base_speed;
    float delta_speed;
    float left_target;
    float right_target;
    int16_t encoder_left;
    int16_t encoder_right;
    int16_t pwm_left;
    int16_t pwm_right;
    float yaw;
    int16_t gyro_z;
    uint8_t imu_valid;
    /* UART1 串口循迹模块的链路状态，供蓝牙诊断使用。 */
    uint8_t uart_wire_raw;
    uint8_t uart_has_data;
    uint16_t uart_rx_count;
    uint16_t uart_request_count;
    /* 主控制层状态：用于将传感器、循迹、速度环和题目状态放在同一帧中。 */
    uint8_t line_lost_ticks;
    uint8_t selected_task;
    uint8_t task_state;
    int16_t line_error;
    float line_filter_output;
} serial_telemetry_t;

typedef struct {
    float base_speed;
    float line_kp;
    float line_kd;
    float line_limit;
    float turn_delta_ratio;
    float turn_speed_scale;
    uint16_t turn_min_ticks;
    uint16_t turn_center_confirm_ticks;
    uint16_t turn_cooldown_ticks;
    uint16_t lost_turn_pos_threshold;
    float filter_alpha;
    float encoder_filter_alpha;
    float speed_kp;
    float speed_ki;
    float speed_kd;
    float speed_limit;
} serial_config_t;

void serial_init(void);
void serial_poll(void);
/* Service only queued TX bytes. Use this for VOFA output when the HC-05
 * command/telemetry protocol is disabled. */
void serial_service_tx(void);
bool serial_take_command(serial_command_t *command);

bool serial_send_telemetry(const serial_telemetry_t *telemetry);
void serial_send_ack(uint8_t sequence, uint8_t command, serial_result_t result);
bool serial_send_config(uint8_t sequence, const serial_config_t *config);
uint16_t serial_get_rx_byte_count(void);
uint16_t serial_get_rx_command_count(void);

/* Non-blocking text diagnostic output on UART_EXTEND (currently 9600 baud). */
void serial_printf(const char *format, ...);

#endif /* DRIVE_SERIAL_SERIAL_H_ */
