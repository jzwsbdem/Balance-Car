#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    TIM_HandleTypeDef* handle;
    uint32_t channel;
    uint8_t isInitialized;
    uint8_t isStarted;
}
PWM;

uint8_t PWMInit(PWM* pwm);
uint8_t PWMStart(PWM* pwm);
uint8_t PWMStop(PWM* pwm);

uint8_t PWMClear(PWM* pwm);
uint8_t PWMSetCompare(PWM* pwm, uint32_t compare);
uint32_t PWMGetPeriod(const PWM* pwm);
