#include "Timer.h"
#include "stm32f4xx_hal.h"

void TimerInit()
{
}

uint32_t TimerGetTick()
{
    return HAL_GetTick();
}
