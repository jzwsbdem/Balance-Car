#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    TIM_HandleTypeDef* handle;
    uint32_t channel;
    uint8_t initialized;
    uint8_t started;
}
PWM;

uint8_t PWMInit(PWM* pwm);
uint8_t PWMStart(PWM* pwm);
uint8_t PWMStop(PWM* pwm);
/* Clear active and pending compare without updating/resetting other channels. */
uint8_t PWMClear(PWM* pwm);
uint8_t PWMSetCompare(PWM* pwm, uint32_t compare);
uint32_t PWMGetPeriod(const PWM* pwm);
