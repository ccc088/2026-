/**
 * @file serial.c
 * @brief 串口格式化输出模块 (UART_EXTEND, 115200)
 */
#include "Drive/Serial/serial.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

void serial_printf(const char *format, ...)
{
    char str[128];
    va_list ap;
    va_start(ap, format);
    vsnprintf(str, sizeof(str), format, ap);
    va_end(ap);

    for (int i = 0; i < strlen(str); i++) {
        DL_UART_Main_transmitDataBlocking(UART_EXTEND_INST, str[i]);
    }
}
