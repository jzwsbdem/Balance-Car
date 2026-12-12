#include "Buzzer.h"

void BuzzerInit(const Buzzer* buzzer)
{
    DigitalOutInit(buzzer);
}

void BuzzerSet(const Buzzer* buzzer, BuzzerState state)
{
    DigitalOutSet(buzzer, state == buzzerOn);
}

void BuzzerReverse(const Buzzer* buzzer)
{
    DigitalOutReverse(buzzer);
}
