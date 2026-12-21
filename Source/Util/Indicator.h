#pragma once
#include "Buzzer.h"
#include "LED.h"
#include <stdint.h>

uint8_t IndicatorInit(const Buzzer* buzzer, const LED* trackLED, const LED* statusLED);
void IndicatorOnTimer();
uint8_t IndicatorTrigger(uint32_t durationMs);
uint8_t IndicatorBeep(uint32_t durationMs);
void IndicatorStop();
uint8_t IndicatorIsActive();
