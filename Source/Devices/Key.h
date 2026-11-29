#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    GPIO_TypeDef* port;
    uint16_t pin;
    uint8_t activeHigh;
    uint8_t sampledPressed;
    uint8_t stablePressed;
    uint8_t pressedEvent;
    uint8_t releasedEvent;
    uint32_t sampleChangedAt;
}
Key;

uint8_t KeyInit(Key* key);
void KeyScanTask();
uint8_t KeyIsPressed(const Key* key);
uint8_t KeyIsPressedEvent(Key* key);
uint8_t KeyIsReleased(Key* key);
uint8_t KeyRegisterInstance(Key* key);
void KeyScanOne(Key* key, uint32_t now);
