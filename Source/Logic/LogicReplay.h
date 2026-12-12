#pragma once
#include "Balance.h"
#include "Reporter.h"
#include <stdint.h>

typedef enum
{
    replayIdle = 0,
    replayRecording,
    replayWaiting,
    replayReady,
    replayRunning,
    replayStopping,
    replayFinished,
    replayFault,
    replayTurning
}
LogicReplayState;

typedef ReporterCode LogicReplayError;

typedef enum
{
    replayPathEmpty = 0,
    replayPathRecording,
    replayPathValid,
    replayPathIncomplete,
    replayPathCapacity
}
LogicReplayPathState;

typedef struct
{
    LogicReplayState state;
    LogicReplayError error;
    LogicReplayPathState pathState;
    uint8_t isActive;
    uint8_t isPositionSet;
    uint8_t isSavedInFlash;
    uint16_t pointCount;
    uint32_t elapsedMs;
    float totalDistance;
    float remainingDistance;
    float posX;
    float posY;
    float targetPosition;
    float targetSpeed;
    float steeringDuty;
    float goalError;
    uint8_t isGoalValid;
}
LogicReplayData;

typedef struct
{
    float speed;
    float lookahead;
    float brakeMargin;
}
LogicReplayConfig;

uint8_t LogicReplayInit();
uint8_t LogicReplayRecordToggle();
void LogicReplayArm();
void LogicReplayStart();
void LogicReplayStop();
uint8_t LogicReplaySavePath();
uint8_t LogicReplayClearPath();
void LogicReplayTask();
LogicReplayState LogicReplayGetState();
const LogicReplayData* LogicReplayGet();
LogicReplayConfig LogicReplayGetConfig();
uint8_t LogicReplaySetConfig(const LogicReplayConfig* config);
