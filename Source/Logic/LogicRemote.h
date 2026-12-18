#pragma once
#include "Balance.h"
#include <stdint.h>

#define REMOTE_MIN_TIMEOUT_S 0.20f
#define REMOTE_MIN_RAMP 0.05f
#define REMOTE_MAX_RAMP 2.0f

typedef enum
{
    remoteIdle = 0,
    remoteWaiting,
    remoteRunning,
    remoteFault
}
LogicRemoteState;

typedef enum
{
    remoteSourceNone = 0,
    remoteSourceWeb,
    remoteSourceBluetooth
}
LogicRemoteSource;

typedef struct
{
    LogicRemoteState state;
    uint8_t isActive;
    uint8_t isDriving;
    LogicRemoteSource source;
    uint8_t isLinked;
    uint32_t lastCommandTick;
    float throttle;
    float turn;
    float targetSpeed;
    float steeringDuty;
}
LogicRemoteData;

typedef struct
{
    float maxSpeed;
    float maxYawRate;
    float timeout;
    float accel;
    float decel;
}
LogicRemoteConfig;

uint8_t LogicRemoteInit();
void LogicRemoteStart();
void LogicRemoteStop();
void LogicRemoteSetInput(float throttle, float turn, uint8_t isHorn);
void LogicRemoteSetTimedInput(float throttle, float turn, uint8_t isHorn, uint32_t tick);
void LogicRemoteResetInput(LogicRemoteSource source);
void LogicRemoteTask();
LogicRemoteState LogicRemoteGetState();
const LogicRemoteData* LogicRemoteGet();
LogicRemoteConfig LogicRemoteGetConfig();
uint8_t LogicRemoteSetConfig(const LogicRemoteConfig* config);
