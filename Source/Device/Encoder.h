#pragma once
#include "stm32f4xx_hal.h"

typedef struct
{
    TIM_HandleTypeDef* handle;
    uint32_t countsPerRev;
    uint8_t invertDir;
    uint16_t previousCounter;
    int32_t countDelta;
    float speedRPM;
    uint8_t initialized;
    uint8_t started;
    uint8_t speedValid;
}
Encoder;

uint8_t EncoderInit(Encoder* encoder);
uint8_t EncoderStart(Encoder* encoder);
uint8_t EncoderStop(Encoder* encoder);
uint8_t EncoderUpdate(Encoder* encoder, uint32_t sampleMs);
int32_t EncoderGetCounter(const Encoder* encoder);
int32_t EncoderGetDelta(const Encoder* encoder);
float EncoderGetSpeedRPM(const Encoder* encoder);
