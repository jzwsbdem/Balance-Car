#include "Timer.h"
#include "stm32f4xx_hal.h"

void TimerInit()
{
    /* HAL owns the existing 1 ms SysTick. */
}

uint32_t GetTimerTick()
{
    return HAL_GetTick();
}
