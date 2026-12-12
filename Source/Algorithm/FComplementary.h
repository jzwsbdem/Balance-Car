#pragma once
#include <stdint.h>

typedef struct
{
    float tau;
    float angle;
    uint8_t isInitialized;
}
FComplementary;

uint8_t FComplementaryInit(FComplementary* filter, float tau, float initialAngle);
uint8_t FComplementaryReset(FComplementary* filter, float initialAngle);

uint8_t FComplementaryUpdate(FComplementary* filter, float referenceAngle, float angleRate, float dt, float referenceWeight);
