#include "PWM.h"

static uint8_t PWMValid(const PWM* pwm)
{
    if (!pwm || !pwm->handle || !pwm->handle->Instance)
        return 0;

    if (pwm->channel != TIM_CHANNEL_1 && pwm->channel != TIM_CHANNEL_2 &&
        pwm->channel != TIM_CHANNEL_3 && pwm->channel != TIM_CHANNEL_4)
        return 0;

    return __HAL_TIM_GET_AUTORELOAD(pwm->handle) > 0 &&
           __HAL_TIM_GET_AUTORELOAD(pwm->handle) < 65535U;
}

uint8_t PWMInit(PWM* pwm)
{
    if (!pwm)
        return 0;

    if (pwm->started)
        return 0;

    pwm->initialized = 0;

    if (!PWMValid(pwm))
        return 0;

    __HAL_TIM_SET_COMPARE(pwm->handle, pwm->channel, 0);
    pwm->initialized = 1;

    return 1;
}

uint8_t PWMStart(PWM* pwm)
{
    if (!PWMValid(pwm) || !pwm->initialized)
        return 0;

    if (pwm->started)
        return 1;

    __HAL_TIM_SET_COMPARE(pwm->handle, pwm->channel, 0);

    if (HAL_TIM_PWM_Start(pwm->handle, pwm->channel) != HAL_OK)
        return 0;

    pwm->started = 1;

    return 1;
}

uint8_t PWMStop(PWM* pwm)
{
    if (!PWMValid(pwm) || !pwm->initialized)
        return 0;

    __HAL_TIM_SET_COMPARE(pwm->handle, pwm->channel, 0);

    if (!pwm->started)
        return 1;

    if (HAL_TIM_PWM_Stop(pwm->handle, pwm->channel) != HAL_OK)
        return 0;

    pwm->started = 0;

    return 1;
}

uint32_t PWMGetPeriod(const PWM* pwm)
{
    if (!PWMValid(pwm))
        return 0;

    return __HAL_TIM_GET_AUTORELOAD(pwm->handle) + 1U;
}

uint8_t PWMSetCompare(PWM* pwm, uint32_t compare)
{
    uint32_t period;

    if (!PWMValid(pwm) || !pwm->initialized)
        return 0;

    period = PWMGetPeriod(pwm);

    if (compare > period)
        compare = period;

    __HAL_TIM_SET_COMPARE(pwm->handle, pwm->channel, compare);

    return 1;
}
