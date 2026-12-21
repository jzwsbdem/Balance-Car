#pragma once
#include "PID.h"
#include <stdint.h>

typedef enum
{
    balanceStopped = 0,
    balanceWaiting,
    balanceRunning,
    balanceFault
}
BalanceState;

typedef enum
{
    balanceSpeed = 0,
    balancePitch
}
BalanceLoop;

typedef struct
{
    float speed;
    float pitch;
    float pitchRate;
}
BalanceInput;

typedef struct
{
    BalanceState state;
    uint8_t isOutputEnabled;
    float targetSpeed;
    float targetPitch;
    float currentPosition;
    float currentSpeed;
    float currentPitch;
    float currentPitchRate;
    float filteredPitchRate;
    float balanceDuty;
    float steeringDuty;
    float leftDuty;
    float rightDuty;
    uint32_t lastOutputTick;
    uint32_t updateIntervalUs;
    uint32_t maxUpdateIntervalUs;
    uint32_t maxImuAgeMs;
}
BalanceData;

typedef struct
{
    float speedTau;
    float pitchRateTau;
}
BalanceFilterConfig;

#define BALANCE_MAX_START_BOOST 5.0f
#define BALANCE_MAX_SPEED_FF 120.0f

float BalanceGetStartBoost();
uint8_t BalanceSetStartBoost(float boost);
float BalanceGetSpeedFeedForward();
uint8_t BalanceSetSpeedFeedForward(float gain);
BalanceFilterConfig BalanceGetFilterConfig();
uint8_t BalanceSetFilterConfig(const BalanceFilterConfig* config);
uint8_t BalanceInit();
void BalanceStart();
void BalanceStop();
uint8_t BalanceCoast();
#define BALANCE_DEFAULT_ACCEL 0.8f
#define BALANCE_DEFAULT_DECEL 1.2f

uint8_t BalanceSetSpeed(float speed);
uint8_t BalanceSetSpeedWithRamp(float speed, float accel, float decel);
uint8_t BalanceSetSteering(float duty);
uint8_t BalanceUpdate(const BalanceInput* input, float dt);
uint8_t BalanceSetGains(BalanceLoop loop, float kp, float ki, float kd);
void BalanceTask();
void BalanceSafetyTick();
const char* BalanceGetConfigError();
const BalanceData* BalanceGet();

uint8_t BalanceGetGains(BalanceLoop loop, PIDGains* gains);
uint8_t BalanceGetMidPitchDeg(float* degrees);
uint8_t BalanceSetMidPitchDeg(float degrees);
