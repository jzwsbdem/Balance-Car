#pragma once
#include "Balance.h"
#include "Reporter.h"
#include <stdint.h>

typedef enum
{
    loop2Idle = 0,
    loop2Waiting,
    loop2Ready,
    loop2AlignA,
    loop2SegAC,
    loop2AlignC,
    loop2SegCB,
    loop2AlignB,
    loop2SegBD,
    loop2AlignD,
    loop2SegDA,
    loop2Stopping,
    loop2Finished,
    loop2Fault
}
LogicLoop2State;

typedef ReporterCode LogicLoop2Error;

typedef struct
{
    LogicLoop2State state;
    LogicLoop2Error error;
    uint8_t isActive;
    uint8_t currentLap;
    uint8_t targetLaps;
    uint32_t elapsedMs;
    float posX;
    float posY;
    float segmentDistance;
    float segmentYaw;
    float linePosition;
    float targetSpeed;
    float targetPosition;
    float steeringDuty;
    float goalError;
    uint8_t isGoalValid;
    uint8_t isPositionSet;
    uint8_t isLineDetected;
    uint8_t isGreyValid;
}
LogicLoop2Data;

typedef struct
{
    float straightSpeed;
    float arcSpeed;
    float brakeMargin;
    float laps;
    float turnLead;
    float goalDecel;
    float accel;
    float cornerDecel;
}
LogicLoop2Route;

uint8_t LogicLoop2Init();
void LogicLoop2Arm();
void LogicLoop2Start();
void LogicLoop2Stop();
void LogicLoop2Task();
LogicLoop2State LogicLoop2GetState();
const LogicLoop2Data* LogicLoop2Get();
LogicLoop2Route LogicLoop2GetRoute();
uint8_t LogicLoop2SetRoute(const LogicLoop2Route* route);
