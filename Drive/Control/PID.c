/**
 * @file PID.c
 * @brief 嵌入式串级PID控制系统实现
 *
 * === 架构总览 ===
 * 外环 (100Hz, 角度环/循迹环):  输入"角度偏差" → PD计算 → 输出"两轮速度差 delta_speed"
 * 内环 (300Hz, 速度环):         输入"速度差+基础速度" → 增量式PID → 输出"PWM值" → 直接驱动电机
 *
 * === 核心概念 ===
 * ┌──────────────────────────────────────────────────────────┐
 * │ Yaw角偏差 (度)                                           │
 * │    ↓                                                     │
 * │ 外环PD: delta_speed = Kp*误差 + Kd*误差变化率            │
 * │    ↓ (限幅 ±outer_limit)                                 │
 * │ 低通滤波: 把剧烈跳动的 delta_speed 平滑一下              │
 * │    ↓                                                     │
 * │ 目标速度: left_target = base_speed - delta_speed         │
 * │           right_target = base_speed + delta_speed        │
 * │           (delta_speed>0 表示右轮快，车左转)             │
 * │    ↓                                                     │
 * │ 内环增量式PID: 分别对左右轮计算 PWM 输出                 │
 * │    error = target_speed - actual_speed (编码器读数)      │
 * │    output = Kp*error + Ki*∫error + Kd*(error变化)        │
 * │    ↓ (限幅 ±inner_limit → 转为PWM 0~1000)               │
 * │ 电机转动 → 编码器反馈 → 闭环                              │
 * └──────────────────────────────────────────────────────────┘
 */

#include "PID.h"
#include "motor.h"   // 内环直接调用 hal_motor_set() 输出PWM
#include <string.h>          // memset 用于结构体清零初始化
#include <math.h>

/* 新车实测约 250 PWM 对应 5 个编码器脉冲/10ms。
 * 前馈负责保持电机连续转动，PID 只补偿左右轮的速度误差。 */
#define SPEED_PWM_FEEDFORWARD  50.0f

/*============================================================================
 * 工具函数
 *============================================================================*/

/**
 * @brief 对称限幅函数
 * @param value 要限幅的值
 * @param limit 限幅绝对值上限 (必须 ≥0)
 * @return 被限制在 [-limit, +limit] 区间内的值
 *
 * 例: clamp(150, 100) → 100
 *     clamp(-80, 100) → -80
 *     clamp(-120, 100) → -100
 */
static inline float clamp(float value, float limit) {
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/* The feedforward part already consumes target_speed * 50 PWM. Limit the
 * I term to the remaining output headroom, otherwise a long straight run
 * leaves both wheels saturated at the PWM limit and steering cannot slow one
 * side down. */
static float speed_integral_limit(const CascadePID_t *pid, float target_speed)
{
    float headroom;

    if (pid->inner_ki <= 0.0f) {
        return 0.0f;
    }
    headroom = pid->inner_limit - (fabsf(target_speed) * SPEED_PWM_FEEDFORWARD);
    return (headroom > 0.0f) ? (headroom / pid->inner_ki) : 0.0f;
}

/*============================================================================
 * PID 初始化
 *============================================================================*/

/**
 * @brief 初始化PID控制器
 * @param pid 指向 CascadePID_t 结构体的指针
 * @note 将所有字段清零（float→0.0f, int→0），然后设置默认参数
 *       默认值只是一个安全的起点，实际参数由 main.c 中的 PID_SetXXX 系列函数覆盖
 */
void PID_Init(CascadePID_t *pid) {
    /* 全字段清零，包括所有的 kp/ki/kd/error/integral 等 */
    memset(pid, 0, sizeof(CascadePID_t));

    /* === 外环默认参数 (IMU角度模式) === */
    pid->outer_kp = 1.0f;        // 角度环比例系数: 1°偏差 → 1mm/s速度差
    pid->outer_kd = 0.1f;        // 角度环微分系数: 抑制角度振荡（角速度阻尼）
    pid->outer_limit = 50.0f;    // 外环输出限幅: 速度差不超过 ±50mm/s

    /* === 外环默认参数 (循迹线偏模式) === */
    pid->line_kp = 1.0f;         // 循迹比例系数: 1mm线偏 → 1mm/s速度差
    pid->line_kd = 0.0f;         // 循迹微分系数 (默认不使用)
    pid->line_limit = 50.0f;     // 循迹输出限幅: 速度差不超过 ±50mm/s

    /* === 低通滤波器 === */
    pid->filter_alpha = 0.3f;    // 滤波系数: 0.2=强滤波(慢但稳), 0.5=弱滤波(快但抖)
                                  // 公式: filter_output = α*新值 + (1-α)*旧值

    /* === 内环默认参数 (速度环，增量式PID) === */
    pid->inner_kp = 1.0f;        // 速度环比例系数: 1mm/s速度误差 → 1个PWM单位
    pid->inner_ki = 0.1f;        // 速度环积分系数: 消除稳态误差（轮子实际速度跟不上的累积修正）
    pid->inner_kd = 0.01f;       // 速度环微分系数: 抑制速度突变振荡
    pid->inner_limit = 50.0f;    // 内环输出限幅: PWM不超过 ±50

    /* === 误差历史清零（增量式PID需要存前两次误差） === */
    pid->inner_error_left[0] = 0.0f;   // 左轮 e[k-1]（上一拍的误差）
    pid->inner_error_left[1] = 0.0f;   // 左轮 e[k-2]（上上拍的误差）
    pid->inner_error_right[0] = 0.0f;  // 右轮 e[k-1]
    pid->inner_error_right[1] = 0.0f;  // 右轮 e[k-2]
    pid->inner_integral_left = 0.0f;   // 左轮积分累积  Σe
    pid->inner_integral_right = 0.0f;  // 右轮积分累积  Σe

    /* === 默认使用IMU角度导航模式 === */
    pid->mode = NAV_MODE_IMU;

    /* === 运行时状态清零 === */
    pid->left_target = 0.0f;     // 左轮目标速度 (mm/s，由外环计算得出)
    pid->right_target = 0.0f;    // 右轮目标速度 (mm/s)
    pid->left_pwm = 0;           // 左轮当前PWM输出值 (-1000 ~ +1000)
    pid->right_pwm = 0;          // 右轮当前PWM输出值
}

/*============================================================================
 * 外环更新 (100Hz) — 角度控制 / 循迹控制
 *============================================================================*/

/**
 * @brief 外环更新 - IMU角度模式 (位置式PD控制器)
 * @param pid         PID控制器指针
 * @param yaw_target  目标Yaw角度 (度)
 * @param yaw_current 当前Yaw角度 (度，由MPU6050 Mahony解算得到)
 *
 * 算法: 位置式PD
 *   error = yaw_target - yaw_current     ← 角度偏差
 *   output = Kp * error + Kd * (error - last_error)  ← P负责比例修正, D负责阻尼
 *   delta_speed = clamp(output)          ← 限幅后作为两轮速度差
 *
 * 角度归一化: 因为Yaw角范围是 [0, 360)，在 ±180° 附近会跳变
 *   例: 目标 350°, 当前 10° → 误差 = 10-350 = -340°, 但实际只需转 +20°
 *   归一化: -340° + 360° = +20° ✓
 *
 * delta_speed > 0 表示右轮快于左轮，小车左转（IMU坐标系右转为正）
 */
void OuterLoop_Update_IMU(CascadePID_t *pid, float yaw_target, float yaw_current) {
    /* 计算角度误差 */
    float error = yaw_target - yaw_current;

    /* 角度归一化到 [-180, 180]，避免0°/360°边界处绕远路 */
    while (error > 180.0f)  error -= 360.0f;   // 355°→-5°
    while (error < -180.0f) error += 360.0f;   // -355°→5°

    /* 位置式PD: output = Kp·error + Kd·(error变化率) */
    float output = pid->outer_kp * error                    // P项: 按角度偏差比例修正
                 + pid->outer_kd * (error - pid->outer_last_error);  // D项: 抑制角度振荡（相当于角速度阻尼）

    /* 保存本次误差，供下个周期算微分 */
    pid->outer_last_error = error;

    /* 外环输出限幅，防止转向过猛 */
    pid->delta_speed = clamp(output, pid->outer_limit);
    // delta_speed 是整个外环的最终输出:
    //   > 0 → 右轮比左轮快 → 小车左转
    //   < 0 → 左轮比右轮快 → 小车右转
}

/**
 * @brief 外环更新 - 循迹线偏模式 (位置式PD控制器)
 * @param pid        PID控制器指针
 * @param line_error 线偏误差 (低位为左偏移，单位取决于灰度传感器)
 *
 * 算法: 与外环IMU模式相同的位置式PD，但用线偏代替角度
 *   output = Kp * line_error + Kd * (line_error - last_line_error)
 *   delta_speed = clamp(output)
 *
 * line_error > 0 表示线在传感器右侧（小车偏左），需要右转
 */
void OuterLoop_Update_Line(CascadePID_t *pid, float line_error) {
    /* 位置式PD: 线偏 → 速度差 */
    float output = pid->line_kp * line_error                    // P项: 按线偏比例转向
                 + pid->line_kd * (line_error - pid->line_last_error);  // D项: 抑制蛇形摆动

    /* 保存本次线偏，供下周期算微分 */
    pid->line_last_error = line_error;

    /* 限幅 */
    pid->delta_speed = clamp(output, pid->line_limit);
}

/*============================================================================
 * 内环更新 (300Hz) — 速度闭环控制
 *============================================================================*/

/**
 * @brief 内环更新 - 速度环 (位置式PID，非标准的"伪增量式")
 * @param pid         PID控制器指针
 * @param base_speed  基础速度 (mm/s)，小车前进的基础线速度
 * @param left_speed  左轮当前实际速度 (mm/s，来自编码器)
 * @param right_speed 右轮当前实际速度 (mm/s，来自编码器)
 *
 * === 算法流程 ===
 *
 * ① 低通滤波: 把外环输出的 delta_speed 平滑化
 *    filter_output = α * delta_speed + (1-α) * filter_output
 *    α=0.2 意味新值只占20%权重 → 响应慢但抗抖动
 *
 * ② 分配目标速度: 把速度差拆到左右轮
 *    left_target  = base_speed - delta_speed
 *    right_target = base_speed + delta_speed
 *    例: base=200, delta=+20 → 左轮180, 右轮220 (右轮快，车左转)
 *
 * ③ 位置式PID: 分别对左右轮计算控制量
 *    error = target - actual
 *    积分项 += error (累积稳态误差)
 *    output = Kp*error + Ki*∫error + Kd*(error - last_error)
 *    PWM = clamp(output)
 *
 * ④ 直接输出: hal_motor_set(left_pwm, right_pwm) 驱动电机
 *
 * @note 此函数由 FSM_Update_300Hz() 调用，每 ~3.33ms 执行一次
 */
void InnerLoop_Update(CascadePID_t *pid, float base_speed, float left_speed, float right_speed) {

    /*------------------- ① 低通滤波 -------------------*/
    /* 把外环输出的剧烈变化的 delta_speed 做一阶低通滤波
     * filter_alpha 越大 → 响应快但毛刺多
     * filter_alpha 越小 → 响应慢但更平滑
     * 当前 α=0.2: 每次仅用20%新值+80%旧值，滤掉高频噪声 */
    /* 二值循迹会在一个控制周期内从线的右侧跳到左侧。若仍按低通滤波
     * 慢慢过零，滤波输出会在数十毫秒内保留旧转向，造成车已经该左转
     * 时仍继续右转。只有方向翻转时立即切换；同向变化仍保持原有滤波。 */
    if (((pid->delta_speed > 0.0f) && (pid->filter_output < 0.0f))
        || ((pid->delta_speed < 0.0f) && (pid->filter_output > 0.0f))) {
        pid->filter_output = pid->delta_speed;
    } else {
        pid->filter_output = pid->filter_alpha * pid->delta_speed
                           + (1.0f - pid->filter_alpha) * pid->filter_output;
    }

    float delta_speed = pid->filter_output;  // 滤波后的速度差

    /*------------------- ② 分配目标速度 -------------------*/
    /* 基础速度 ± 速度差 → 左右轮各自的目标速度
     * delta_speed > 0: 右轮目标更高 → 车左转
     * delta_speed < 0: 左轮目标更高 → 车右转 */
    pid->left_target  = base_speed - delta_speed;
    pid->right_target = base_speed + delta_speed;

    /* 低基础速度转直角时，速度差可能大于基础速度。
     * 例如 base=-5, delta=12 会让一侧目标变成 +7，直接反向顶电机。
     * 保留原来的左右转向公式，但禁止目标速度跨过 0。 */
    if (base_speed < 0.0f) {
        if (pid->left_target > 0.0f)  pid->left_target = 0.0f;
        if (pid->right_target > 0.0f) pid->right_target = 0.0f;
    } else if (base_speed > 0.0f) {
        if (pid->left_target < 0.0f)  pid->left_target = 0.0f;
        if (pid->right_target < 0.0f) pid->right_target = 0.0f;
    }

    /*------------------- ③ 左轮位置式PID -------------------*/
    /* 计算左轮速度误差 */
    float left_error = pid->left_target - left_speed;

    /* 积分项累加（消除稳态误差的核心: 只要还有误差就一直累加积分） */
    pid->inner_integral_left += left_error;

    /* 积分限幅 — 防止积分饱和 (integral windup)
     * 如果轮子卡住，误差一直存在，积分会无限增长。
     * 一旦松开轮子，巨大的积分会让PWM拉满，电机飞转。
     * 积分限幅按 inner_limit / Ki 换算，让积分项本身不会超过输出上限。 */
    float left_integral_limit = speed_integral_limit(pid, pid->left_target);
    pid->inner_integral_left = clamp(pid->inner_integral_left, left_integral_limit);
    /* 循迹运行时两轮目标不允许跨过零。速度略高于目标时应松开
     * PWM 滑行，而不是由积分项累积出反向扭矩，否则离散编码器会
     * 造成正反 PWM 交替，表现为电机一卡一卡。 */
    if ((base_speed > 0.0f) && (pid->inner_integral_left < 0.0f)) {
        pid->inner_integral_left = 0.0f;
    } else if ((base_speed < 0.0f) && (pid->inner_integral_left > 0.0f)) {
        pid->inner_integral_left = 0.0f;
    }

    /* 位置式PID: P项 + I项 + D项
     * P项: 当前误差 * Kp  — 主要驱动力，"偏差多少补多少"
     * I项: 累积误差 * Ki  — "历史欠账一次还清"（消除稳态静差）
     * D项: 误差变化 * Kd  — "踩刹车"（抑制超调和振荡） */
    float left_output = pid->left_target * SPEED_PWM_FEEDFORWARD                // 前馈: 维持目标速度
                      + pid->inner_kp * left_error                              // P: 比例
                      + pid->inner_ki * pid->inner_integral_left                // I: 积分
                      + pid->inner_kd * (left_error - pid->inner_error_left[0]); // D: 微分

    /* 输出限幅 → 转为 PWM 值 (-inner_limit~+inner_limit)
     * 正=前进, 负=后退, 0=停止 */
    left_output = clamp(left_output, pid->inner_limit);
    if ((base_speed > 0.0f) && (left_output < 0.0f)) {
        left_output = 0.0f;
    } else if ((base_speed < 0.0f) && (left_output > 0.0f)) {
        left_output = 0.0f;
    }
    pid->left_pwm = (int16_t)left_output;

    /*------------------- ④ 右轮位置式PID -------------------*/
    /* 计算右轮速度误差 */
    float right_error = pid->right_target - right_speed;

    /* 积分项累加 */
    pid->inner_integral_right += right_error;
    float right_integral_limit = speed_integral_limit(pid, pid->right_target);
    pid->inner_integral_right = clamp(pid->inner_integral_right, right_integral_limit);
    if ((base_speed > 0.0f) && (pid->inner_integral_right < 0.0f)) {
        pid->inner_integral_right = 0.0f;
    } else if ((base_speed < 0.0f) && (pid->inner_integral_right > 0.0f)) {
        pid->inner_integral_right = 0.0f;
    }

    /* 位置式PID */
    float right_output = pid->right_target * SPEED_PWM_FEEDFORWARD
                       + pid->inner_kp * right_error
                       + pid->inner_ki * pid->inner_integral_right
                       + pid->inner_kd * (right_error - pid->inner_error_right[0]);

    /* 输出限幅 */
    right_output = clamp(right_output, pid->inner_limit);
    if ((base_speed > 0.0f) && (right_output < 0.0f)) {
        right_output = 0.0f;
    } else if ((base_speed < 0.0f) && (right_output > 0.0f)) {
        right_output = 0.0f;
    }
    pid->right_pwm = (int16_t)right_output;

    /*------------------- ⑤ 驱动电机 -------------------*/
    /* 直接调用 HAL 层输出 PWM 到 TB6612 驱动芯片
     * left_pwm >0 → 左轮前进, <0 → 左轮后退 */
    hal_motor_set(pid->left_pwm, pid->right_pwm);

    /*------------------- ⑥ 保存误差历史 -------------------*/
    /* 本次误差存为 e[k-1]，供下周期算微分用 */
    pid->inner_error_left[0]  = left_error;
    pid->inner_error_right[0] = right_error;
    /* 注意: e[k-2] 在此实现中未使用（保留给标准增量式PID的升级空间） */
}

/*============================================================================
 * 参数配置接口
 *============================================================================*/

/**
 * @brief 设置IMU外环PD参数
 * @param kp    比例系数 — 1°角度偏差产生多大速度差
 *               例: 当前值 10.0 = "偏1° → 速度差10mm/s"
 *               调大: 转向更猛，回正更快，但可能振荡
 *               调小: 转向柔和，但回正慢，走不直
 * @param kd    微分系数 — 抑制角度变化速度（角速度阻尼）
 *               例: 当前值 0.1 = 给角速度加小的阻尼力
 *               调大: 抑制振荡，但太高会让车"懒得动"
 * @param limit 外环输出限幅 — 速度差上限 (mm/s)
 *               例: 当前值 100.0 = "转弯时左右轮速度差最多 ±100mm/s"
 */
void PID_SetIMU_PD(CascadePID_t *pid, float kp, float kd, float limit) {
    pid->outer_kp = kp;
    pid->outer_kd = kd;
    pid->outer_limit = limit;
}

/**
 * @brief 设置循迹外环PD参数
 * @param kp    比例系数 — 1单位线偏产生多大速度差
 * @param kd    微分系数 — 抑制蛇形摆动
 * @param limit 外环输出限幅
 */
void PID_SetLine_P(CascadePID_t *pid, float kp, float kd, float limit) {
    pid->line_kp = kp;
    pid->line_kd = kd;
    pid->line_limit = limit;
}

/**
 * @brief 设置速度内环PID参数
 * @param kp    比例系数 — 1mm/s速度误差 → 多少PWM
 *               例: 当前值 1.0 = "差1mm/s → PWM加1"
 *               调大: 响应更快，但可能过冲振荡
 *               调小: 响应慢，懒洋洋
 * @param ki    积分系数 — 消除稳态误差（轮子一直差一点跟不上）
 *               例: 当前值 0.05 = "每积累20mm/s误差 → 额外加1 PWM"
 *               调大: 快速消除静差，但可能超调
 *               调小: 静差消除慢
 * @param kd    微分系数 — 抑制超调和振荡（"踩刹车"）
 *               例: 当前值 0.02 = 轻踩刹车
 *               调大: 抑制过冲，但太高会放大噪声
 * @param limit PWM输出限幅
 */
void PID_SetSpeed_PID(CascadePID_t *pid, float kp, float ki, float kd, float limit) {
    pid->inner_kp = kp;
    pid->inner_ki = ki;
    pid->inner_kd = kd;
    pid->inner_limit = limit;
}

/**
 * @brief 设置低通滤波器系数
 * @param alpha 滤波系数，范围建议 [0.1, 0.5]
 *               filter_output = α * 新delta_speed + (1-α) * 旧filter_output
 *               0.1: 极强滤波，响应很慢，但非常平滑
 *               0.5: 弱滤波，响应快，但可能抖动
 *               当前 0.2: 偏保守，适合比赛场景的稳定需求
 */
void PID_SetFilter(CascadePID_t *pid, float alpha) {
    if (alpha >= 0.1f && alpha <= 0.5f) {
        pid->filter_alpha = alpha;
    }
}

/**
 * @brief 切换导航模式 (IMU角度 or 循迹线偏)
 * @param mode NAV_MODE_IMU=0(角度控制), NAV_MODE_LINE=1(循线控制)
 */
void PID_SetMode(CascadePID_t *pid, NavMode_t mode) {
    pid->mode = mode;
}

/*============================================================================
 * 复位接口
 *============================================================================*/

/**
 * @brief 复位PID运行时状态（仅清计算中间量，保留参数）
 *
 * 何时调用:
 * - 模式切换时（IMU↔循迹）
 * - 停车后重新启动
 * - 参数修改后（清掉旧的积分/微分历史）
 *
 * 不清除: 所有 Kp/Ki/Kd/limit/alpha/mode
 * 清  除: 误差历史、积分累积、滤波状态、目标速度、PWM输出
 */
void PID_ResetRuntime(CascadePID_t *pid) {
    /* 外环状态 */
    pid->outer_last_error = 0.0f;    // 清角度误差历史
    pid->line_last_error = 0.0f;     // 清循迹误差历史
    pid->delta_speed = 0.0f;         // 外环输出归零（不转向）

    /* 滤波器状态 */
    pid->filter_output = 0.0f;       // 滤波输出归零

    /* 内环状态 */
    pid->inner_error_left[0]  = 0.0f;   // 清左轮误差历史
    pid->inner_error_left[1]  = 0.0f;
    pid->inner_error_right[0] = 0.0f;   // 清右轮误差历史
    pid->inner_error_right[1] = 0.0f;
    pid->inner_integral_left  = 0.0f;   // 清左轮积分（最重要，否则启动会抽）
    pid->inner_integral_right = 0.0f;   // 清右轮积分

    /* 目标速度和PWM输出归零 */
    pid->left_target  = 0.0f;
    pid->right_target = 0.0f;
    pid->left_pwm  = 0;
    pid->right_pwm = 0;
}

/**
 * @brief 完全复位PID控制器（清状态 + 停电机）
 *
 * 与 PID_ResetRuntime 的区别: 额外调用 hal_motor_set(0,0) 物理停止电机
 * 用在: 紧急停车、退出运行模式
 */
void PID_Reset(CascadePID_t *pid) {
    PID_ResetRuntime(pid);
    hal_motor_set(0, 0);  // 物理停转
}

/*============================================================================
 * 状态查询接口
 *============================================================================*/

/**
 * @brief 获取内环目标速度（只读，用于调试输出）
 * @param left_target  输出: 左轮目标速度 (mm/s)
 * @param right_target 输出: 右轮目标速度 (mm/s)
 */
void InnerLoop_GetTargetSpeed(CascadePID_t *pid, float *left_target, float *right_target) {
    if (left_target  != NULL) *left_target  = pid->left_target;
    if (right_target != NULL) *right_target = pid->right_target;
}

/**
 * @brief 获取当前PWM输出值（只读，用于调试/CSV上报）
 * @param left_pwm  输出: 左轮PWM (-1000~+1000)
 * @param right_pwm 输出: 右轮PWM (-1000~+1000)
 */
void InnerLoop_GetPWM(CascadePID_t *pid, int16_t *left_pwm, int16_t *right_pwm) {
    if (left_pwm  != NULL) *left_pwm  = pid->left_pwm;
    if (right_pwm != NULL) *right_pwm = pid->right_pwm;
}
