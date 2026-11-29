#pragma once
#include "stm32f4xx.h"

static inline uint32_t CriticalEnter()
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    __DMB();

    return primask;
}

static inline void CriticalExit(uint32_t primask)
{
    __DMB();
    __set_PRIMASK(primask);
}
