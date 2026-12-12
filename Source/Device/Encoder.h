#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    TIM_HandleTypeDef* handle;
    float countsPerRev;
    uint8_t isDirInverted;
    uint16_t previousCounter;
    int32_t countDelta;
    float speedRPM;
    uint8_t isInitialized;
    uint8_t isStarted;
    uint8_t isSpeedValid;
}
Encoder;

uint8_t EncoderInit(Encoder* encoder);
uint8_t EncoderStart(Encoder* encoder);
uint8_t EncoderStop(Encoder* encoder);

void EncoderReset(Encoder* encoder);
uint8_t EncoderUpdate(Encoder* encoder, uint32_t sampleMs);
int32_t EncoderGetCounter(const Encoder* encoder);
int32_t EncoderGetDelta(const Encoder* encoder);
float EncoderGetSpeedRPM(const Encoder* encoder);
