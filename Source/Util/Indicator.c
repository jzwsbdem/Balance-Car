#include "Indicator.h"
#include "Scheduler.h"
#include <limits.h>

static const Buzzer* indicatorBuzzer;
static const LED* indicatorLED;
static uint8_t isActive;
static uint8_t isInitialized;

void IndicatorInit(const Buzzer* buzzer, const LED* led)
{
    IndicatorStop();
    indicatorBuzzer = buzzer;
    indicatorLED = led;
    isInitialized = (buzzer || led) ? 1U : 0U;
}

uint8_t IndicatorTrigger(uint32_t durationMs)
{
    uint8_t isScheduled;

    if (!isInitialized || !durationMs || durationMs > INT32_MAX)
        return 0;

    isScheduled = TaskExists(IndicatorStop) ? TaskSetPeriod(durationMs, IndicatorStop) : TaskRegister(durationMs, IndicatorStop);
    if (!isScheduled)
        return 0;

    if (indicatorBuzzer)
        BuzzerSet(indicatorBuzzer, buzzerOn);
    if (indicatorLED)
        LEDSet(indicatorLED, ledOn);
    isActive = 1;
    return 1;
}

void IndicatorStop()
{
    TaskUnregister(IndicatorStop);
    if (indicatorBuzzer)
        BuzzerSet(indicatorBuzzer, buzzerOff);
    if (indicatorLED)
        LEDSet(indicatorLED, ledOff);
    isActive = 0;
}

uint8_t IndicatorIsActive()
{
    return isActive;
}
