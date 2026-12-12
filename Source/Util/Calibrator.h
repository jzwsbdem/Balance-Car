#pragma once
#include <stdint.h>

typedef enum
{
    calibratorIdle = 0,
    calibratorRunning,
    calibratorDone,
    calibratorFault
}
CalibratorState;

typedef struct
{
    CalibratorState state;
    uint32_t elapsedMs;
    uint8_t isCalibrated;
}
CalibratorData;

uint8_t CalibratorStart();
const CalibratorData* CalibratorGet();
