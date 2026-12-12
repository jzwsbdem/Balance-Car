#pragma once
#include <stdint.h>

typedef struct
{
    uint8_t mode, phase, error, lap, targetLaps;
    uint8_t canStart, isActive;
}
TelemetryMode;

typedef struct
{

    float values[15];
    TelemetryMode mode;
    uint8_t flags, ioFlags, balanceState;
    uint8_t pathState, isPathSaved, storageState;
    uint16_t pointCount;
    float goalError, goalYawError;
    uint8_t isGoalValid;
}
TelemetryData;

TelemetryMode TelemetryGetMode();
void TelemetryRead(TelemetryData* data);
