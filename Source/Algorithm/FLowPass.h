#pragma once
#include <stdint.h>

typedef struct
{
    float tau;  
    float value;
    uint8_t isInitialized;
}
FLowPass;

uint8_t FLowPassInit(FLowPass* filter, float tau, float initialValue);
uint8_t FLowPassReset(FLowPass* filter, float initialValue);

uint8_t FLowPassUpdate(FLowPass* filter, float input, float dt);
