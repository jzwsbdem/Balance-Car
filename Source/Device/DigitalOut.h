#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    GPIO_TypeDef* port;
    uint16_t pin;
    uint8_t isActiveHigh;
}
DigitalOut;

void DigitalOutInit(const DigitalOut* device);
void DigitalOutSet(const DigitalOut* device, uint8_t isOn);
void DigitalOutReverse(const DigitalOut* device);
