/**
 * @file    encoder.c
 * @brief   Encoder driver - TIMG input capture (pulse count + speed)
 *
 * Encoder1: TIMG0, CCP0=PA23, CCP1=PA24 (encoder signal on CCP1)
 * Encoder2: TIMG8, CCP0=PB6,  CCP1=PB7
 * Clock: 32MHz BUSCLK, no prescaler
 */

#include "Drive/Encoder/encoder.h"
#include "ti_msp_dl_config.h"

#define ENCODER_LEFT_SIGN   1
#define ENCODER_RIGHT_SIGN  1

/* ---- Global variables (updated in ISR) ---- */
static volatile int32_t  encoder1_pulse_count = 0;
static volatile int32_t  encoder2_pulse_count = 0;
static volatile uint32_t encoder1_phase_a_edges = 0;
static volatile uint32_t encoder1_phase_b_edges = 0;
static volatile uint32_t encoder2_phase_a_edges = 0;
static volatile uint32_t encoder2_phase_b_edges = 0;
static volatile uint32_t encoder1_edge_time   = 0;
static volatile uint32_t encoder2_edge_time   = 0;
static volatile uint32_t encoder1_pulse_width = 0;
static volatile uint32_t encoder2_pulse_width = 0;

/* ---- TIMG0 ISR: Encoder1 (正交解码) ---- */
void TIMG0_IRQHandler(void)
{
    uint32_t status = DL_TimerG_getRawInterruptStatus(
        CAPTURE_ENCODER_lb_INST,
        DL_TIMER_INTERRUPT_CC0_UP_EVENT | DL_TIMER_INTERRUPT_CC1_UP_EVENT);

    /* CCP0 (PA23): B 相, pulse width */
    if (status & DL_TIMER_INTERRUPT_CC0_UP_EVENT) {
        encoder1_phase_b_edges++;
        encoder1_pulse_width =
            DL_TimerG_getCaptureCompareValue(CAPTURE_ENCODER_lb_INST, DL_TIMER_CC_0_INDEX);
        DL_TimerG_clearInterruptStatus(CAPTURE_ENCODER_lb_INST, DL_TIMER_INTERRUPT_CC0_UP_EVENT);
    }

    /* CCP1 (PA24): A 相, 正交解码判方向 */
    if (status & DL_TIMER_INTERRUPT_CC1_UP_EVENT) {
        encoder1_phase_a_edges++;
        /* A相上升沿时读取B相电平: B=高→正转加, B=低→反转减 */
        if (DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_23))
            encoder1_pulse_count++;
        else
            encoder1_pulse_count--;

        encoder1_edge_time =
            DL_TimerG_getCaptureCompareValue(CAPTURE_ENCODER_lb_INST, DL_TIMER_CC_1_INDEX);
        DL_TimerG_clearInterruptStatus(CAPTURE_ENCODER_lb_INST, DL_TIMER_INTERRUPT_CC1_UP_EVENT);
    }
}

/* ---- TIMG8 ISR: Encoder2 (正交解码) ---- */
void TIMG8_IRQHandler(void)
{
    uint32_t status = DL_TimerG_getRawInterruptStatus(
        CAPTURE_ENCODER_rb_INST,
        DL_TIMER_INTERRUPT_CC0_UP_EVENT | DL_TIMER_INTERRUPT_CC1_UP_EVENT);

    /* CCP0 (PB6): B 相, pulse width */
    if (status & DL_TIMER_INTERRUPT_CC0_UP_EVENT) {
        encoder2_phase_b_edges++;
        encoder2_pulse_width =
            DL_TimerG_getCaptureCompareValue(CAPTURE_ENCODER_rb_INST, DL_TIMER_CC_0_INDEX);
        DL_TimerG_clearInterruptStatus(CAPTURE_ENCODER_rb_INST, DL_TIMER_INTERRUPT_CC0_UP_EVENT);
    }

    /* CCP1 (PB7): A 相, 正交解码判方向 */
    if (status & DL_TIMER_INTERRUPT_CC1_UP_EVENT) {
        encoder2_phase_a_edges++;
        /* A相上升沿时读取B相电平: B=高→正转加, B=低→反转减 */
        if (DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_6))
            encoder2_pulse_count++;
        else
            encoder2_pulse_count--;

        encoder2_edge_time =
            DL_TimerG_getCaptureCompareValue(CAPTURE_ENCODER_rb_INST, DL_TIMER_CC_1_INDEX);
        DL_TimerG_clearInterruptStatus(CAPTURE_ENCODER_rb_INST, DL_TIMER_INTERRUPT_CC1_UP_EVENT);
    }
}

/* ---- Init ---- */
void encoder_init(void)
{
    DL_TimerG_enableInterrupt(CAPTURE_ENCODER_lb_INST,
        DL_TIMER_INTERRUPT_CC0_UP_EVENT | DL_TIMER_INTERRUPT_CC1_UP_EVENT);
    NVIC_EnableIRQ(CAPTURE_ENCODER_lb_INST_INT_IRQN);
    DL_TimerG_startCounter(CAPTURE_ENCODER_lb_INST);

    DL_TimerG_enableInterrupt(CAPTURE_ENCODER_rb_INST,
        DL_TIMER_INTERRUPT_CC0_UP_EVENT | DL_TIMER_INTERRUPT_CC1_UP_EVENT);
    NVIC_EnableIRQ(CAPTURE_ENCODER_rb_INST_INT_IRQN);
    DL_TimerG_startCounter(CAPTURE_ENCODER_rb_INST);
}

/* ---- Pulse count ---- */
int32_t encoder1_get_count(void) { return encoder1_pulse_count; }
int32_t encoder2_get_count(void) { return encoder2_pulse_count; }
uint32_t encoder1_get_phase_a_edges(void) { return encoder1_phase_a_edges; }
uint32_t encoder1_get_phase_b_edges(void) { return encoder1_phase_b_edges; }
uint32_t encoder2_get_phase_a_edges(void) { return encoder2_phase_a_edges; }
uint32_t encoder2_get_phase_b_edges(void) { return encoder2_phase_b_edges; }
void encoder1_clear(void)
{
    encoder1_pulse_count = 0;
    encoder1_phase_a_edges = 0;
    encoder1_phase_b_edges = 0;
}
void encoder2_clear(void)
{
    encoder2_pulse_count = 0;
    encoder2_phase_a_edges = 0;
    encoder2_phase_b_edges = 0;
}

/* ---- Speed ---- */
int32_t encoder1_get_speed(void)
{
    if (encoder1_edge_time == 0) return 0;
    return (int32_t)(32000000UL / encoder1_edge_time);
}
int32_t encoder2_get_speed(void)
{
    if (encoder2_edge_time == 0) return 0;
    return (int32_t)(32000000UL / encoder2_edge_time);
}

/* ---- Compat layer ---- */
static int8_t  s_left_sign  = 1;
static int8_t  s_right_sign = 1;
static int32_t s_prev_left  = 0;
static int32_t s_prev_right = 0;
static encoder_speed_t s_speed_cached     = {0, 0};
static int32_t         s_left_accumulated  = 0;
static int32_t         s_right_accumulated = 0;

void hal_encoder_init(void)
{
    encoder_init();
    hal_encoder_reset();
}

void hal_encoder_get_delta(int16_t *dL, int16_t *dR)
{
    int32_t cur_l = encoder1_get_count();
    int32_t cur_r = encoder2_get_count();
    int32_t delta_l = (int32_t)(cur_l - s_prev_left);
    int32_t delta_r = (int32_t)(cur_r - s_prev_right);
    s_prev_left  = cur_l;
    s_prev_right = cur_r;
    if (dL) *dL = (int16_t)(delta_l * s_left_sign);
    if (dR) *dR = (int16_t)(delta_r * s_right_sign);
}

void hal_encoder_get_speed(encoder_speed_t *speed)
{
    if (!speed) return;
    hal_encoder_update_speed_cache();
    *speed = s_speed_cached;
}

void hal_encoder_update_speed_cache(void)
{
    int16_t dl, dr;
    hal_encoder_get_delta(&dl, &dr);
    s_speed_cached.left  = dl;
    s_speed_cached.right = dr;
    s_left_accumulated  += dl;
    s_right_accumulated += dr;
}

void hal_encoder_reset(void)
{
    encoder1_clear();
    encoder2_clear();
    s_prev_left  = encoder1_get_count();
    s_prev_right = encoder2_get_count();
    s_speed_cached.left  = 0;
    s_speed_cached.right = 0;
    s_left_accumulated  = 0;
    s_right_accumulated = 0;
}

void hal_encoder_get_speed_cached(encoder_speed_t *speed)
{
    if (speed) *speed = s_speed_cached;
}
