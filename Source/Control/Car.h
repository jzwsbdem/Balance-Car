#pragma once
#include <stdint.h>

typedef enum
{
    carNone = 0,
    carHold,
    carLoop1,
    carLoop2,
    carReplay,
    carRemote
}
CarMode;

typedef enum
{
    carOk = 0,
    carNoMode,
    carBusy,
    carNoPath,
    carFailed
}
CarResult;

void CarInit();
CarMode CarGetMode();
CarResult CarSelectMode(CarMode mode);
CarResult CarPrepare();
uint8_t CarCanStart();
CarResult CarStart();
CarResult CarStop();
CarResult CarRecordToggle();
CarResult CarCalibrate();
uint8_t CarIsBusy();
