#include "Delay.h"
#include "stm32f4xx.h"

void DelayInit()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t DelayGetCycleCount()
{
    return DWT->CYCCNT;
}

uint32_t DelayCyclesToUs(uint32_t cycles)
{
    uint32_t cyclesPerUs = SystemCoreClock / 1000000U;

    return cyclesPerUs ? cycles / cyclesPerUs : 0;
}

void DelayUs(uint32_t microseconds)
{
    uint32_t chunk;
    uint32_t start;
    uint32_t cycles;

    while (microseconds)
    {
        chunk = microseconds > 1000U ? 1000U : microseconds;
        start = DelayGetCycleCount();
        cycles = chunk * (SystemCoreClock / 1000000U);

        while ((uint32_t)(DelayGetCycleCount() - start) < cycles)
        {
        }

        microseconds -= chunk;
    }
}

void DelayMs(uint32_t milliseconds)
{
    while (milliseconds--)
        DelayUs(1000U);
}
