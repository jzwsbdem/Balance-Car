#include "Indicator.h"
#include "Balance.h"
#include "Scheduler.h"
#include "Timer.h"
#include "tim.h"
#include <limits.h>

#define INDICATOR_PERIOD_MS 5U
#define INDICATOR_IDLE_HALF_PERIOD_MS 500U
#define INDICATOR_BALANCE_HALF_PERIOD_MS 125U
#define INDICATOR_PWM_TICKS 2000U
#define INDICATOR_PWM_MIN_TICKS 10U

static const Buzzer* indicatorBuzzer;
static const LED* trackLED;
static const LED* statusLED;
static uint32_t breathTick;
static uint8_t wasBalancing;
static uint8_t isActive;
static uint8_t isInitialized;
static volatile uint16_t statusOnTicks;
static uint16_t pwmOnTicks;
static uint8_t isPwmOnPhase;

static void IndicatorTask()
{
    uint32_t now = TimerGetTick();
    uint8_t isBalancing = BalanceGet()->state == balanceRunning;
    uint32_t halfPeriod = isBalancing ? INDICATOR_BALANCE_HALF_PERIOD_MS : INDICATOR_IDLE_HALF_PERIOD_MS;
    uint32_t period = halfPeriod * 2U;
    uint32_t phase;

    if (isBalancing != wasBalancing)
    {
        wasBalancing = isBalancing;
        breathTick = now;
    }
    phase = (now - breathTick) % period;
    breathTick = now - phase;
    uint16_t onTicks = (uint16_t)((phase <= halfPeriod ? phase : period - phase) * INDICATOR_PWM_TICKS / halfPeriod);
    if (onTicks < INDICATOR_PWM_MIN_TICKS)
        onTicks = 0U;
    else if (onTicks > INDICATOR_PWM_TICKS - INDICATOR_PWM_MIN_TICKS)
        onTicks = INDICATOR_PWM_TICKS;
    statusOnTicks = onTicks;
}

void IndicatorOnTimer()
{
    uint16_t interval = INDICATOR_PWM_TICKS;

    __HAL_TIM_DISABLE(&htim7);
    if (isPwmOnPhase)
    {
        LEDSet(statusLED, ledOff);
        interval -= pwmOnTicks;
        isPwmOnPhase = 0;
    }
    else
    {
        pwmOnTicks = statusOnTicks;
        LEDSet(statusLED, pwmOnTicks ? ledOn : ledOff);
        if (pwmOnTicks && pwmOnTicks < INDICATOR_PWM_TICKS)
        {
            interval = pwmOnTicks;
            isPwmOnPhase = 1;
        }
    }
    __HAL_TIM_SET_AUTORELOAD(&htim7, interval - 1U);
    __HAL_TIM_SET_COUNTER(&htim7, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE(&htim7);
}

uint8_t IndicatorInit(const Buzzer* buzzer, const LED* track, const LED* status)
{
    IndicatorStop();
    indicatorBuzzer = buzzer;
    trackLED = track;
    statusLED = status;
    isInitialized = (buzzer || track) ? 1U : 0U;
    breathTick = TimerGetTick();
    wasBalancing = BalanceGet()->state == balanceRunning;
    if (!statusLED)
        return 1;

    LEDSet(statusLED, ledOff);
    if (!TaskRegister(INDICATOR_PERIOD_MS, IndicatorTask))
        return 0;
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    return HAL_TIM_Base_Start_IT(&htim7) == HAL_OK;
}

static uint8_t IndicatorStart(uint32_t durationMs, uint8_t useTrackLED)
{
    uint8_t isScheduled;

    if (!isInitialized || !durationMs || durationMs > INT32_MAX)
        return 0;

    isScheduled = TaskExists(IndicatorStop) ? TaskSetPeriod(durationMs, IndicatorStop) : TaskRegister(durationMs, IndicatorStop);
    if (!isScheduled)
        return 0;

    if (indicatorBuzzer)
        BuzzerSet(indicatorBuzzer, buzzerOn);
    if (useTrackLED && trackLED)
        LEDSet(trackLED, ledOn);
    isActive = 1;
    return 1;
}

uint8_t IndicatorTrigger(uint32_t durationMs)
{
    return IndicatorStart(durationMs, 1);
}

uint8_t IndicatorBeep(uint32_t durationMs)
{
    return IndicatorStart(durationMs, 0);
}

void IndicatorStop()
{
    TaskUnregister(IndicatorStop);
    if (indicatorBuzzer)
        BuzzerSet(indicatorBuzzer, buzzerOff);
    if (trackLED)
        LEDSet(trackLED, ledOff);
    isActive = 0;
}

uint8_t IndicatorIsActive()
{
    return isActive;
}
