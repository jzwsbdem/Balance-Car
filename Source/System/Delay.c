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
    /* Bound each wait to 1 ms so the 32-bit cycle count cannot overflow. */
    while (microseconds)
    {
        uint32_t chunk = microseconds > 1000U ? 1000U : microseconds;
        uint32_t start = DelayGetCycleCount();
        uint32_t cycles = chunk * (SystemCoreClock / 1000000U);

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
