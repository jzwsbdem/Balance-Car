#pragma once
#include <stdint.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
}
PIDGains;

typedef struct
{
    float kp;
    float ki;
    float kd;

    float outputLimit;
    float integralLimit;

    float integral;
    float output;
    uint8_t isIntegralEnabled;
}
PID;

uint8_t PIDInit(PID* pid);

void PIDReset(PID* pid);

void PIDSetIntegralEnabled(PID* pid, uint8_t isEnabled);
uint8_t PIDSetGains(PID* pid, float kp, float ki, float kd);
uint8_t PIDGetGains(const PID* pid, PIDGains* gains);
uint8_t PIDSetLimits(PID* pid, float outputLimit, float integralLimit);
uint8_t PIDUpdate(PID* pid, float error, float feedbackRate, float dt);
