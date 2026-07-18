#include "LADRC.h"

void LADRC_Init(LADRC_t *adr, float h, float b0, float w0, float wc)
{
    adr->h     = h;
    adr->b0    = b0;

    /* 带宽法: beta1/2/3 由观测器带宽 w0 决定 */
    adr->beta1 = 3.0f * w0;
    adr->beta2 = 3.0f * w0 * w0;
    adr->beta3 = w0 * w0 * w0;

    /* PD反馈增益由控制器带宽 wc 决定 */
    adr->kp = wc * wc;
    adr->kd = 2.0f * wc;

    adr->z1 = 0.0f;
    adr->z2 = 0.0f;
    adr->z3 = 0.0f;
    adr->u_prev = 0.0f;
}

void LADRC_Reset(LADRC_t *adr)
{
    adr->z1 = 0.0f;
    adr->z2 = 0.0f;
    adr->z3 = 0.0f;
    adr->u_prev = 0.0f;
}

float LADRC_Calc(LADRC_t *adr, float v, float y)
{
    float e, u0, u;

    /* ---- ① ESO扩张状态观测器 ---- */
    e = adr->z1 - y;
    adr->z1 += adr->h * (adr->z2 - adr->beta1 * e);
    adr->z2 += adr->h * (adr->z3 - adr->beta2 * e + adr->b0 * adr->u_prev);
    adr->z3 -= adr->h * adr->beta3 * e;

    /* ---- ② PD误差反馈 ---- */
    u0 = adr->kp * (v - adr->z1) + adr->kd * (0.0f - adr->z2);

    /* ---- ③ 扰动补偿 ---- */
    u = u0 - adr->z3 / adr->b0;

    /* 限幅 ±200 (对应外环line_limit) */
    if (u > 200.0f)  u = 200.0f;
    if (u < -200.0f) u = -200.0f;

    adr->u_prev = u;
    return u;
}