#ifndef __LADRC_H__
#define __LADRC_H__

/** @brief 二阶线性自抗扰控制器 (LADRC) */
typedef struct {
    float h;                   /* 采样周期 (10ms=0.01) */
    float b0;                  /* 被控对象增益 */
    float beta1, beta2, beta3; /* ESO观测器带宽增益 */
    float kp, kd;              /* PD反馈增益 */
    float z1, z2, z3;          /* ESO状态: 位置/速度/扰动 */
    float u_prev;              /* 上一周期控制量 */
} LADRC_t;

/** @brief 初始化LADRC (带宽法)
 *  @param h   采样周期 (0.01 = 10ms)
 *  @param b0  对象增益 (delta_speed → line_pos变化率)
 *  @param w0  观测器带宽 (越大扰动估计越快, 建议 wc*3)
 *  @param wc  控制器带宽 (越大转向越猛)
 */
void LADRC_Init(LADRC_t *adr, float h, float b0, float w0, float wc);

/** @brief LADRC单步计算
 *  @param v  目标值 (循迹目标=0, 线居中)
 *  @param y  当前实际值 (line_pos)
 *  @return   控制量 delta_speed (限幅 ±200)
 */
float LADRC_Calc(LADRC_t *adr, float v, float y);

/** @brief 复位ESO状态 (Key2启动时调用) */
void LADRC_Reset(LADRC_t *adr);

#endif