/**
 * @file motor.c
 * @brief 电机HAL适配层实现
 *
 * PID 输出 → TB6612 Set_Speed 的桥接:
 *   left_pwm  → Set_Speed(MOTOR_A, duty)
 *   right_pwm → Set_Speed(MOTOR_B, duty)
 *   duty = pwm / 10  (范围: -1000~+1000 → -100~+100)
 */
#include "motor.h"
#include "../TB6612.h"

void hal_motor_set(int16_t left_pwm, int16_t right_pwm)
{
    int8_t left_duty  = (int8_t)(left_pwm  / 10);
    int8_t right_duty = (int8_t)(right_pwm / 10);

    Set_Speed(MOTOR_A, left_duty);
    Set_Speed(MOTOR_B, right_duty);
}
