/**
 * @file serial.c
 * @brief Non-blocking UART_EXTEND transport for an HC-05 link.
 */
#include "Drive/Serial/serial.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define SERIAL_SOF0             0xAAU
#define SERIAL_SOF1             0x55U
#define SERIAL_MAX_PAYLOAD       48U
#define SERIAL_TX_BUFFER_SIZE   512U
/* 蓝牙模块恢复接到 UART3；原 WIT UART1 专供串口循迹模块。 */
#define SERIAL_UART_INST         UART_EXTEND_INST

typedef enum {
    RX_WAIT_SOF0 = 0,
    RX_WAIT_SOF1,
    RX_TYPE,
    RX_SEQUENCE,
    RX_LENGTH,
    RX_PAYLOAD,
    RX_CRC_LO,
    RX_CRC_HI
} rx_state_t;

static uint8_t tx_buffer[SERIAL_TX_BUFFER_SIZE];
static uint16_t tx_head;
static uint16_t tx_tail;

static rx_state_t rx_state;
static uint8_t rx_type;
static uint8_t rx_sequence;
static uint8_t rx_length;
static uint8_t rx_index;
static uint8_t rx_payload[SERIAL_MAX_PAYLOAD];
static uint16_t rx_crc;
static serial_command_t pending_command;
static bool command_pending;
static uint16_t rx_byte_count;
static uint16_t rx_command_count;

static uint16_t crc16_ibm_update(uint16_t crc, uint8_t data)
{
    uint8_t bit;

    crc ^= data;
    for (bit = 0; bit < 8U; ++bit) {
        crc = (crc & 1U) ? (uint16_t)((crc >> 1U) ^ 0xA001U) : (uint16_t)(crc >> 1U);
    }
    return crc;
}

static uint16_t crc16_ibm(const uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t index;

    for (index = 0; index < length; ++index) {
        crc = crc16_ibm_update(crc, data[index]);
    }
    return crc;
}

static uint16_t tx_free(void)
{
    if (tx_head >= tx_tail) {
        return (uint16_t)(SERIAL_TX_BUFFER_SIZE - (tx_head - tx_tail) - 1U);
    }
    return (uint16_t)(tx_tail - tx_head - 1U);
}

static void tx_push(uint8_t data)
{
    tx_buffer[tx_head] = data;
    tx_head = (uint16_t)((tx_head + 1U) % SERIAL_TX_BUFFER_SIZE);
}

static bool serial_send_frame(uint8_t type, uint8_t sequence,
                              const uint8_t *payload, uint8_t length)
{
    uint8_t crc_data[3U + SERIAL_MAX_PAYLOAD];
    uint16_t crc;
    uint8_t index;
    uint16_t required = (uint16_t)length + 7U;

    if ((length > SERIAL_MAX_PAYLOAD) || (tx_free() < required)) {
        return false;
    }

    crc_data[0] = type;
    crc_data[1] = sequence;
    crc_data[2] = length;
    if (length != 0U) {
        memcpy(&crc_data[3], payload, length);
    }
    crc = crc16_ibm(crc_data, (uint8_t)(length + 3U));

    tx_push(SERIAL_SOF0);
    tx_push(SERIAL_SOF1);
    tx_push(type);
    tx_push(sequence);
    tx_push(length);
    for (index = 0; index < length; ++index) {
        tx_push(payload[index]);
    }
    tx_push((uint8_t)(crc & 0xFFU));
    tx_push((uint8_t)(crc >> 8U));
    return true;
}

static void put_u16(uint8_t *buffer, uint8_t *index, uint16_t value)
{
    buffer[(*index)++] = (uint8_t)(value & 0xFFU);
    buffer[(*index)++] = (uint8_t)(value >> 8U);
}

static void put_i16(uint8_t *buffer, uint8_t *index, int16_t value)
{
    put_u16(buffer, index, (uint16_t)value);
}

static void put_i32(uint8_t *buffer, uint8_t *index, int32_t value)
{
    buffer[(*index)++] = (uint8_t)(value & 0xFF);
    buffer[(*index)++] = (uint8_t)((uint32_t)value >> 8U);
    buffer[(*index)++] = (uint8_t)((uint32_t)value >> 16U);
    buffer[(*index)++] = (uint8_t)((uint32_t)value >> 24U);
}

static int16_t scale_i16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 32767.0f) {
        return 32767;
    }
    if (scaled < -32768.0f) {
        return -32768;
    }
    return (int16_t)scaled;
}

static int32_t scale_i32(float value, float scale)
{
    return (int32_t)(value * scale);
}

static void serial_flush_tx(void)
{
    uint16_t contiguous;
    uint32_t written;

    if ((tx_head == tx_tail) || DL_UART_Main_isTXFIFOFull(SERIAL_UART_INST)) {
        return;
    }

    contiguous = (tx_head > tx_tail) ? (uint16_t)(tx_head - tx_tail)
                                      : (uint16_t)(SERIAL_TX_BUFFER_SIZE - tx_tail);
    written = DL_UART_Main_fillTXFIFO(SERIAL_UART_INST, &tx_buffer[tx_tail], contiguous);
    tx_tail = (uint16_t)((tx_tail + written) % SERIAL_TX_BUFFER_SIZE);
}

static void rx_reset(void)
{
    rx_state = RX_WAIT_SOF0;
    rx_index = 0U;
}

static void rx_complete_frame(void)
{
    if ((rx_type == SERIAL_PACKET_COMMAND) && (rx_length >= 1U)) {
        rx_command_count++;
        if (rx_length > (SERIAL_MAX_COMMAND_PAYLOAD + 1U)) {
            serial_send_ack(rx_sequence, rx_payload[0], SERIAL_RESULT_BAD_LENGTH);
            return;
        }
        if (command_pending) {
            serial_send_ack(rx_sequence, rx_payload[0], SERIAL_RESULT_BUSY);
            return;
        }
        pending_command.sequence = rx_sequence;
        pending_command.command = rx_payload[0];
        pending_command.length = (uint8_t)(rx_length - 1U);
        if (pending_command.length != 0U) {
            memcpy(pending_command.payload, &rx_payload[1], pending_command.length);
        }
        command_pending = true;
    }
}

static void rx_byte(uint8_t data)
{
    switch (rx_state) {
    case RX_WAIT_SOF0:
        if (data == SERIAL_SOF0) {
            rx_state = RX_WAIT_SOF1;
        }
        break;

    case RX_WAIT_SOF1:
        rx_state = (data == SERIAL_SOF1) ? RX_TYPE : RX_WAIT_SOF0;
        break;

    case RX_TYPE:
        rx_type = data;
        rx_state = RX_SEQUENCE;
        break;

    case RX_SEQUENCE:
        rx_sequence = data;
        rx_state = RX_LENGTH;
        break;

    case RX_LENGTH:
        rx_length = data;
        rx_index = 0U;
        rx_state = (data <= SERIAL_MAX_PAYLOAD) ? ((data == 0U) ? RX_CRC_LO : RX_PAYLOAD)
                                                  : RX_WAIT_SOF0;
        break;

    case RX_PAYLOAD:
        rx_payload[rx_index++] = data;
        if (rx_index >= rx_length) {
            rx_state = RX_CRC_LO;
        }
        break;

    case RX_CRC_LO:
        rx_crc = data;
        rx_state = RX_CRC_HI;
        break;

    case RX_CRC_HI: {
        uint8_t crc_data[3U + SERIAL_MAX_PAYLOAD];
        uint16_t expected_crc;

        rx_crc |= (uint16_t)data << 8U;
        crc_data[0] = rx_type;
        crc_data[1] = rx_sequence;
        crc_data[2] = rx_length;
        if (rx_length != 0U) {
            memcpy(&crc_data[3], rx_payload, rx_length);
        }
        expected_crc = crc16_ibm(crc_data, (uint8_t)(rx_length + 3U));
        if (expected_crc == rx_crc) {
            rx_complete_frame();
        }
        rx_reset();
        break;
    }

    default:
        rx_reset();
        break;
    }
}

void serial_init(void)
{
    tx_head = 0U;
    tx_tail = 0U;
    command_pending = false;
    rx_byte_count = 0U;
    rx_command_count = 0U;
    rx_reset();
}

void serial_poll(void)
{
    serial_flush_tx();
    while (!DL_UART_Main_isRXFIFOEmpty(SERIAL_UART_INST)) {
        rx_byte_count++;
        rx_byte((uint8_t)DL_UART_Main_receiveData(SERIAL_UART_INST));
    }
    serial_flush_tx();
}

void serial_service_tx(void)
{
    serial_flush_tx();
}

bool serial_take_command(serial_command_t *command)
{
    if (!command_pending) {
        return false;
    }
    *command = pending_command;
    command_pending = false;
    return true;
}

bool serial_send_telemetry(const serial_telemetry_t *telemetry)
{
    uint8_t payload[48];
    uint8_t index = 0U;

    put_i32(payload, &index, (int32_t)telemetry->tick_10ms);
    payload[index++] = telemetry->running;
    payload[index++] = telemetry->turn_state;
    payload[index++] = (uint8_t)telemetry->turn_dir;
    payload[index++] = telemetry->raw;
    put_i16(payload, &index, telemetry->line_pos);
    put_i16(payload, &index, scale_i16(telemetry->base_speed, 100.0f));
    put_i16(payload, &index, scale_i16(telemetry->delta_speed, 100.0f));
    put_i16(payload, &index, scale_i16(telemetry->left_target, 100.0f));
    put_i16(payload, &index, scale_i16(telemetry->right_target, 100.0f));
    put_i16(payload, &index, telemetry->encoder_left);
    put_i16(payload, &index, telemetry->encoder_right);
    put_i16(payload, &index, telemetry->pwm_left);
    put_i16(payload, &index, telemetry->pwm_right);
    put_i16(payload, &index, scale_i16(telemetry->yaw, 10.0f));
    put_i16(payload, &index, telemetry->gyro_z);
    payload[index++] = telemetry->imu_valid;
    payload[index++] = telemetry->uart_wire_raw;
    payload[index++] = telemetry->uart_has_data;
    put_u16(payload, &index, telemetry->uart_rx_count);
    put_u16(payload, &index, telemetry->uart_request_count);
    payload[index++] = telemetry->line_lost_ticks;
    payload[index++] = telemetry->selected_task;
    payload[index++] = telemetry->task_state;
    put_i16(payload, &index, telemetry->line_error);
    put_i16(payload, &index, scale_i16(telemetry->line_filter_output, 100.0f));
    return serial_send_frame(SERIAL_PACKET_TELEMETRY, 0U, payload, index);
}

void serial_send_ack(uint8_t sequence, uint8_t command, serial_result_t result)
{
    uint8_t payload[3];

    payload[0] = SERIAL_PROTOCOL_VERSION;
    payload[1] = command;
    payload[2] = (uint8_t)result;
    (void)serial_send_frame(SERIAL_PACKET_ACK, sequence, payload, sizeof(payload));
}

bool serial_send_config(uint8_t sequence, const serial_config_t *config)
{
    uint8_t payload[48];
    uint8_t index = 0U;

    payload[index++] = SERIAL_PROTOCOL_VERSION;
    put_i16(payload, &index, scale_i16(config->base_speed, 100.0f));
    put_i32(payload, &index, scale_i32(config->line_kp, 1000000.0f));
    put_i32(payload, &index, scale_i32(config->line_kd, 1000000.0f));
    put_i16(payload, &index, scale_i16(config->line_limit, 100.0f));
    put_i16(payload, &index, scale_i16(config->turn_delta_ratio, 1000.0f));
    put_i16(payload, &index, scale_i16(config->turn_speed_scale, 1000.0f));
    put_u16(payload, &index, config->turn_min_ticks);
    put_u16(payload, &index, config->turn_center_confirm_ticks);
    put_u16(payload, &index, config->turn_cooldown_ticks);
    put_u16(payload, &index, config->lost_turn_pos_threshold);
    put_i16(payload, &index, scale_i16(config->filter_alpha, 1000.0f));
    put_i16(payload, &index, scale_i16(config->encoder_filter_alpha, 1000.0f));
    put_i16(payload, &index, scale_i16(config->speed_kp, 100.0f));
    put_i16(payload, &index, scale_i16(config->speed_ki, 100.0f));
    put_i16(payload, &index, scale_i16(config->speed_kd, 100.0f));
    put_i16(payload, &index, scale_i16(config->speed_limit, 100.0f));
    return serial_send_frame(SERIAL_PACKET_CONFIG, sequence, payload, index);
}

uint16_t serial_get_rx_byte_count(void)
{
    return rx_byte_count;
}

uint16_t serial_get_rx_command_count(void)
{
    return rx_command_count;
}

void serial_printf(const char *format, ...)
{
    char text[256];
    va_list args;
    size_t length;
    size_t index;

    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);

    length = strlen(text);
    /* 日志不能阻塞 10 ms 控制周期。缓冲区不足时丢弃整行，下一周期
     * 会继续输出，而不是让电机控制因逐字节等待 UART 而抖动。 */
    if (tx_free() < length) {
        return;
    }

    for (index = 0U; index < length; ++index) {
        tx_push((uint8_t)text[index]);
    }
    serial_flush_tx();
}
