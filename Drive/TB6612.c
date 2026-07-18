#include "TB6612.h"

void Motor_Init(void)
{
    DL_TimerG_startCounter(PWM_MOTOR_A_INST);
    DL_TimerG_startCounter(PWM_MOTOR_B_INST);
}

void Motor_Off(void)
{
    Set_Speed(MOTOR_A, 0);
    Set_Speed(MOTOR_B, 0);
}

void Set_Speed(uint8_t side, int8_t duty)
{
    /* PID负=前进，MOTOR_A插座反焊需取反补偿 */
    if (side == MOTOR_A) duty = -duty;

    uint32_t compareValue = 0;
    uint8_t absDuty = (duty < 0) ? (-duty) : duty;

    if (duty != 0)
    {
        compareValue = (3200 * absDuty) / 100;
    }

    if (side == MOTOR_A)
    {
        if (duty > 0)
        {
            DL_TimerG_setCaptureCompareValue(PWM_MOTOR_A_INST, compareValue, DL_TIMER_CC_0_INDEX);
            DL_GPIO_setPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_AIN1_PIN);
            DL_GPIO_clearPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_AIN2_PIN);
        }
        else if (duty < 0)
        {
            DL_TimerG_setCaptureCompareValue(PWM_MOTOR_A_INST, compareValue, DL_TIMER_CC_0_INDEX);
            DL_GPIO_setPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_AIN2_PIN);
            DL_GPIO_clearPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_AIN1_PIN);
        }
        else
        {
            DL_TimerG_setCaptureCompareValue(PWM_MOTOR_A_INST, 0, DL_TIMER_CC_0_INDEX);
            DL_GPIO_clearPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_AIN1_PIN | GPIO_MOTOR_PIN_AIN2_PIN);
        }
    }
    else
    {
        if (duty > 0)
        {
            DL_TimerG_setCaptureCompareValue(PWM_MOTOR_B_INST, compareValue, DL_TIMER_CC_0_INDEX);
            DL_GPIO_setPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_BIN1_PIN);
            DL_GPIO_clearPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_BIN2_PIN);
        }
        else if (duty < 0)
        {
            DL_TimerG_setCaptureCompareValue(PWM_MOTOR_B_INST, compareValue, DL_TIMER_CC_0_INDEX);
            DL_GPIO_setPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_BIN2_PIN);
            DL_GPIO_clearPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_BIN1_PIN);
        }
        else
        {
            DL_TimerG_setCaptureCompareValue(PWM_MOTOR_B_INST, 0, DL_TIMER_CC_0_INDEX);
            DL_GPIO_clearPins(GPIO_MOTOR_PORT, GPIO_MOTOR_PIN_BIN1_PIN | GPIO_MOTOR_PIN_BIN2_PIN);
        }
    }
}
