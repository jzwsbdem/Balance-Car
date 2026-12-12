#pragma once
#include "PID.h"
#include <stdint.h>

typedef enum
{
    steeringOff = 0,
    steeringYawHold,
    steeringYawRate
}
SteeringMode;



typedef struct
{
    float yaw;
    float yawRate;
}
SteeringInput;

typedef struct
{
    SteeringMode mode;
    float targetYaw;
    float targetYawRate;
    float currentYaw;
    float currentYawRate;
    float yawError;
    float outputDuty;
    uint8_t isValid;
}
SteeringData;

typedef struct
{
    PID yawPID;
    PID ratePID;
    SteeringData data;
    uint8_t isInitialized;
}
Steering;

uint8_t SteeringInit(Steering* steering);
void SteeringReset(Steering* steering);
void SteeringSetOff(Steering* steering);
uint8_t SteeringSetYawTarget(Steering* steering, float targetYaw);
uint8_t SteeringSetYawRateTarget(Steering* steering, float targetYawRate);
uint8_t SteeringGetSharedYawKp(float* value);
uint8_t SteeringSetSharedYawKp(float value);
uint8_t SteeringGetSharedRateKp(float* value);
uint8_t SteeringSetSharedRateKp(float value);
uint8_t SteeringUpdate(Steering* steering, const SteeringInput* input, float dt);
float SteeringWrapAngle(float angle);
