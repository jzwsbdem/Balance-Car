#pragma once
#include "stm32f4xx_hal.h"

// clang-format off
typedef struct
{
    GPIO_TypeDef* port;
    uint16_t pin;
    uint8_t activeHigh;
}
DigitalOut;
// clang-format on

void DigitalOutInit(const DigitalOut* device);
void DigitalOutSet(const DigitalOut* device, uint8_t on);
void DigitalOutReverse(const DigitalOut* device);
