/**
 * @file PID.h
 * @brief 嵌入式串级PID控制系统（外环100Hz + 内环300Hz）
 */

#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* 导航模式枚举 */
typedef enum {
    NAV_MODE_IMU = 0,     // IMU角度控制模式（PD控制器）
    NAV_MODE_LINE = 1     // 循迹线偏控制模式（PD控制器）
} NavMode_t;

/* 串级PID控制器结构体 */
typedef struct {
    /* 外环PD参数（IMU角度环） */
    float outer_kp;
    float outer_kd;
    float outer_limit;
    float outer_last_error;

    /* 循迹PD参数（线偏环） */
    float line_kp;
    float line_kd;
    float line_limit;
    float line_last_error;

    /* 外环输出（两轮速度差，单位mm/s  ） */
    float delta_speed;  // 目标速度差（mm/s），正值表示右轮快于左轮

    /* 低通滤波器参数 */
    float filter_alpha;        // 滤波系数（0.1~0.5）
    float filter_output;       // 滤波器输出状态（滤波后的速度差）

    /* 内环增量式PID参数（速度环） */
    float inner_kp;
    float inner_ki;
    float inner_kd;
    float inner_limit;           // PWM输出限幅
    float inner_error_left[2];  // 左轮误差历史：[0]=e[k-1], [1]=e[k-2]
    float inner_error_right[2]; // 右轮误差历史：[0]=e[k-1], [1]=e[k-2]
    float inner_integral_left;   // 左轮积分累积
    float inner_integral_right;  // 右轮积分累积

    /* 内环速度输出状态（mm/s） */
    float left_target;         // 左轮目标速度
    float right_target;       // 右轮目标速度

    /* 电机PWM输出状态 */
    int16_t left_pwm;         // 左轮PWM输出
    int16_t right_pwm;       // 右轮PWM输出

    /* 运行模式 */
    NavMode_t mode;
} CascadePID_t;

/* 初始化接口 */
void PID_Init(CascadePID_t *pid);

/* 外环更新接口（100Hz调用） */
void OuterLoop_Update_IMU(CascadePID_t *pid, float yaw_target, float yaw_current);
void OuterLoop_Update_Line(CascadePID_t *pid, float line_error);

/* 内环更新接口（300Hz调用）
 * @param base_speed 基础速度(mm/s)
 * @param left_speed 左轮当前速度(mm/s)
 * @param right_speed 右轮当前速度(mm/s)
 * @note 内部封装目标速度存储、误差历史更新和电机PWM输出 */
void InnerLoop_Update(CascadePID_t *pid, float base_speed, float left_speed, float right_speed);

/* 参数配置接口 */
void PID_SetIMU_PD(CascadePID_t *pid, float kp, float kd, float limit);
void PID_SetLine_P(CascadePID_t *pid, float kp, float kd, float limit);
void PID_SetSpeed_PID(CascadePID_t *pid, float kp, float ki, float kd, float limit);
void PID_SetFilter(CascadePID_t *pid, float alpha);

/* 模式切换和复位接口 */
void PID_SetMode(CascadePID_t *pid, NavMode_t mode);
void PID_ResetRuntime(CascadePID_t *pid);
void PID_Reset(CascadePID_t *pid);

/* 内环状态获取接口 */
void InnerLoop_GetTargetSpeed(CascadePID_t *pid, float *left_target, float *right_target);
void InnerLoop_GetPWM(CascadePID_t *pid, int16_t *left_pwm, int16_t *right_pwm);

#endif /* __PID_H */
