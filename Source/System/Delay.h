#pragma once
#include <stdint.h>
void DelayInit();
void DelayUs(uint32_t microseconds);
void DelayMs(uint32_t milliseconds);
uint32_t DelayGetCycleCount();
uint32_t DelayCyclesToUs(uint32_t cycles);
