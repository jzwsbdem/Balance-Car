#pragma once
#include <stdint.h>

typedef struct
{
    float samples[3];
    float value;
    uint8_t index;
    uint8_t isInitialized;
}
FMedian;


uint8_t FMedianInit(FMedian* filter, float initialValue);
uint8_t FMedianReset(FMedian* filter, float initialValue);
uint8_t FMedianUpdate(FMedian* filter, float input);
