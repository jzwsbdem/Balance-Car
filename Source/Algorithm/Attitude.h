#pragma once
#include <stdint.h>

typedef struct
{
    float accelX;
    float accelY;
    float accelZ;

    float gyroX;
    float gyroY;
    float gyroZ;
}
AttitudeInput;

typedef struct
{
    float accelX;
    float accelY;
    float accelZ;

    float gyroX;
    float gyroY;
    float gyroZ;

    float roll;
    float pitch;

    uint32_t lastTick;
    uint8_t isCalibrated;
    uint8_t isValid;
}
AttitudeData;

void AttitudeInit();
void AttitudeCalibrate();
uint8_t AttitudeUpdate(const AttitudeInput* input, uint32_t now);
const AttitudeData* AttitudeGet();
