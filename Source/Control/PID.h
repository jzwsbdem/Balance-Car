#pragma once
#include <stdint.h>

typedef struct
{
    float kP;
    float kI;
    float kD;

    float outputMin;
    float outputMax;
    float integralMin;
    float integralMax;

    float integral;
    float previousFeedback;
    float output;
    uint8_t hasPrevious;
    uint8_t initialized;
}
PID;

uint8_t PIDInit(PID* pid, float kP, float kI, float kD,
                float outputMin, float outputMax, float integralMin, float integralMax);

void PIDReset(PID* pid);

float PIDCalculate(PID* pid, float target, float feedback, float dt);
