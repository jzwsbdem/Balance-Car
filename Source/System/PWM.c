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

    pwm->initialized = 1;
    return PWMClear(pwm);
}

uint8_t PWMStart(PWM* pwm)
{
    if (!PWMValid(pwm) || !pwm->initialized)
        return 0;

    if (pwm->started)
        return 1;

    if (!PWMClear(pwm))
        return 0;

    if (HAL_TIM_PWM_Start(pwm->handle, pwm->channel) != HAL_OK)
        return 0;

    pwm->started = 1;

    return 1;
}

uint8_t PWMStop(PWM* pwm)
{
    if (!PWMValid(pwm) || !pwm->initialized)
        return 0;

    if (!PWMClear(pwm))
        return 0;

    if (!pwm->started)
        return 1;

    if (HAL_TIM_PWM_Stop(pwm->handle, pwm->channel) != HAL_OK)
        return 0;

    pwm->started = 0;

    return 1;
}

uint8_t PWMClear(PWM* pwm)
{
    TIM_TypeDef* timer;
    volatile uint32_t* modeRegister;
    uint32_t preloadMask;
    uint32_t savedPreload;
    uint32_t channelMask;
    uint32_t savedEnable;

    if (!PWMValid(pwm) || !pwm->initialized)
        return 0;

    timer = pwm->handle->Instance;
    modeRegister = pwm->channel <= TIM_CHANNEL_2 ? &timer->CCMR1 : &timer->CCMR2;
    preloadMask = (pwm->channel == TIM_CHANNEL_1 || pwm->channel == TIM_CHANNEL_3) ? TIM_CCMR1_OC1PE : TIM_CCMR1_OC2PE;
    channelMask = TIM_CCER_CC1E << pwm->channel;
    savedEnable = timer->CCER & channelMask;
    savedPreload = *modeRegister & preloadMask;

    /* Gate this output while clearing its active CCR, then restore its configuration.
       Do not force a timer update: other channels may share the same timer. */
    timer->CCER &= ~channelMask;
    *modeRegister &= ~preloadMask;
    __HAL_TIM_SET_COMPARE(pwm->handle, pwm->channel, 0);
    *modeRegister |= savedPreload;
    timer->CCER |= savedEnable;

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
