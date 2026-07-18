#ifndef __SERIAL_H__
#define __SERIAL_H__

#include "ti_msp_dl_config.h"

/** @brief 格式化串口输出 (类似 printf, 通过 UART_EXTEND 发送) */
void serial_printf(const char *format, ...);

#endif /* __SERIAL_H__ */
