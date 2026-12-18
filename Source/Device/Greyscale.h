#pragma once
#include "I2CBus.h"

#define GREYSCALE_CHANNEL_COUNT 8U

typedef struct
{
    const I2CBus* bus;
    uint8_t address;
    uint8_t version;
    uint8_t initLines;
    uint8_t pingStage;
    uint8_t pingReply;
    uint8_t versionStage;
    uint8_t isNormalized;
    uint8_t isInitialized;
}
Greyscale;

typedef struct
{
    uint32_t frame;
    uint32_t tick;
    uint8_t values[GREYSCALE_CHANNEL_COUNT];
    uint8_t digital;
    uint8_t error;
    uint8_t isValid;
}
GreyscaleData;

uint8_t GreyscaleInit(Greyscale* sensor);
void GreyscaleTask();
const GreyscaleData* GreyscaleGetData();
uint8_t GreyscaleReadData(const Greyscale* sensor, GreyscaleData* data);
uint8_t GreyscaleReadDigital(const Greyscale* sensor, uint8_t* value);
uint8_t GreyscaleReadError(const Greyscale* sensor, uint8_t* error);
