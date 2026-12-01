#include "LED.h"

void LEDInit(const LED* led)
{
    DigitalOutInit(led);
}

void LEDSet(const LED* led, LEDState state)
{
    DigitalOutSet(led, state == ledOn);
}

void LEDReverse(const LED* led)
{
    DigitalOutReverse(led);
}
