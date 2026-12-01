#pragma once
#include "DigitalOut.h"
typedef DigitalOut LED;

typedef enum
{
    ledOff = 0,
    ledOn = 1
}
LEDState;

void LEDInit(const LED* led);
void LEDSet(const LED* led, LEDState state);
void LEDReverse(const LED* led);
