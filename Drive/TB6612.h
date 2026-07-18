#ifndef __TB6612_H__
#define __TB6612_H__

#include "ti_msp_dl_config.h"

/* 电机编号 */
#define MOTOR_A  0
#define MOTOR_B  1

/* 函数声明 */
void Motor_Init(void);
void Motor_Off(void);
void Set_Speed(uint8_t side, int8_t duty);

#endif
