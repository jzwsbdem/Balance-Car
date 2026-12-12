#pragma once
#include "Buzzer.h"
#include "LED.h"
#include <stdint.h>

void IndicatorInit(const Buzzer* buzzer, const LED* led);
uint8_t IndicatorTrigger(uint32_t durationMs);
void IndicatorStop();
uint8_t IndicatorIsActive();
