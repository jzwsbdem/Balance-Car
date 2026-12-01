#pragma once
#include <stdint.h>

typedef struct
{
    float kp;
    float ki;
    float kd;

    float outputLimit;
    float integralLimit;

    float integral;
    float output;
    uint8_t integralEnabled;
}
PID;

uint8_t PIDInit(PID* pid);
/* Reset clears state and preserves the integral enable setting. */
void PIDReset(PID* pid);
/* Pausing holds the current I contribution; setting ki to zero clears it. */
void PIDSetIntegralEnabled(PID* pid, uint8_t enabled);
uint8_t PIDSetGains(PID* pid, float kp, float ki, float kd);
uint8_t PIDSetLimits(PID* pid, float outputLimit, float integralLimit);
uint8_t PIDUpdate(PID* pid, float error, float feedbackRate, float dt);