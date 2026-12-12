#pragma once
#include "DigitalOut.h"
typedef DigitalOut Buzzer;

typedef enum
{
    buzzerOff = 0,
    buzzerOn = 1
}
BuzzerState;

void BuzzerInit(const Buzzer* buzzer);
void BuzzerSet(const Buzzer* buzzer, BuzzerState state);
void BuzzerReverse(const Buzzer* buzzer);
