#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    GPIO_TypeDef* port;
    uint16_t pin;
    uint8_t isActiveHigh;
    uint8_t isSampledPressed;
    uint8_t isStablePressed;
    uint8_t isPressPending;
    uint8_t isReleasePending;
    uint32_t sampleChangedTick;
}
Key;

uint8_t KeyInit(Key* key);
void KeyScanTask();
uint8_t KeyIsPressed(const Key* key);
uint8_t KeyTakePressed(Key* key);
uint8_t KeyTakeReleased(Key* key);
void KeyTrigger(Key* key);
