#pragma once
#include "Balance.h"
#include "Attitude.h"
#include "PID.h"

typedef struct
{
    BalanceData balance;
    AttitudeData attitude;

    PIDGains positionGains;
    PIDGains speedGains;
    PIDGains pitchGains;

    uint32_t lastTick;
    uint32_t attitudeAgeMs;
    uint8_t isAttitudeValid;
    uint8_t isGainsValid;
}
MonitorData;

const MonitorData* MonitorGet();
