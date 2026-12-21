#pragma once
#include "Balance.h"
#include "Reporter.h"
#include <stdint.h>

typedef enum
{
    loop1Idle = 0,
    loop1Waiting,
    loop1Ready,
    loop1SegAB,
    loop1SegBC,
    loop1SegCD,
    loop1SegDA,
    loop1Stopping,
    loop1Finished,
    loop1Fault
}
LogicLoop1State;

typedef ReporterCode LogicLoop1Error;

typedef struct
{
    LogicLoop1State state;
    LogicLoop1Error error;
    uint8_t isActive;
    uint8_t isPositionSet;
    uint32_t elapsedMs;
    float segmentDistance;
    float segmentYaw;
    float linePosition;
    float targetSpeed;
    float targetPosition;
    float steeringDuty;
    float goalError;
    float goalYawError;
    uint8_t isGoalValid;
    uint8_t isLineDetected;
    uint8_t isGreyValid;
}
LogicLoop1Data;

typedef struct
{
    float straightSpeed;
    float arcSpeed;
    float brakeMargin;
    float goalDecel;
}
LogicLoop1Route;

typedef enum
{
    loop1YawKp = 0,
    loop1RateKp,
    loop1LineKp,
    loop1LineKd
}
LogicLoop1Tuning;

uint8_t LogicLoop1GetTuning(LogicLoop1Tuning id, float* value);
uint8_t LogicLoop1SetTuning(LogicLoop1Tuning id, float value);
LogicLoop1Route LogicLoop1GetRoute();
uint8_t LogicLoop1SetRoute(const LogicLoop1Route* route);
uint8_t LogicLoop1Init();
void LogicLoop1Arm();
void LogicLoop1Start();
uint8_t LogicLoop1GetGains(PIDGains* gains);
uint8_t LogicLoop1SetGains(float kp, float ki, float kd);
void LogicLoop1Stop();
void LogicLoop1Task();
LogicLoop1State LogicLoop1GetState();
const LogicLoop1Data* LogicLoop1Get();
