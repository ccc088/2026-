/**
 * @file motor.h
 * @brief 电机HAL适配层 — 桥接PID输出与TB6612驱动
 *
 * PID 输出 PWM 范围: -1000 ~ +1000
 * TB6612 Set_Speed 范围: -100 ~ +100
 * 适配: duty = pwm / 10
 */
#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

/** @brief 设置左右电机 PWM，正=前进，负=后退 */
void hal_motor_set(int16_t left_pwm, int16_t right_pwm);

#endif
