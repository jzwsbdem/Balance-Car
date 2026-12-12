#pragma once
#include "Balance.h"
#include "PID.h"

typedef struct
{
    float targetPosition;
    float targetSpeed;
    uint8_t isActive;
    uint8_t isPositionSet;
}
LogicHoldData;

uint8_t LogicHoldInit();
void LogicHoldStart();
void LogicHoldStop();
void LogicHoldTask();
BalanceState LogicHoldGetState();
const LogicHoldData* LogicHoldGet();
uint8_t LogicHoldSetGains(float kp, float ki, float kd);
uint8_t LogicHoldGetGains(PIDGains* gains);
float LogicHoldGetSpeedLimit();
uint8_t LogicHoldSetSpeedLimit(float limit);
